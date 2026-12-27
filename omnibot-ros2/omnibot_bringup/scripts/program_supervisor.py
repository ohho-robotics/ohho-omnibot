#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Start and stop the robot programs listed in config/programs.yaml.

/ohho/programs/command  std_msgs/String  {"id": "slam_2d", "action": "start"}
/ohho/programs/status   std_msgs/String  latched JSON, republished each second

Clients reach these through rosbridge, so ohho-gateway authenticates them.
"""

from __future__ import annotations

import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

_HERE = Path(__file__).resolve().parent
if str(_HERE) not in sys.path:
    sys.path.insert(0, str(_HERE))

import program_supervisor_logic as logic

import rclpy
import yaml
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

COMMAND_TOPIC = "/ohho/programs/command"
STATUS_TOPIC = "/ohho/programs/status"


def _package_exists(name: str) -> bool:
    try:
        get_package_prefix(name)
    except PackageNotFoundError:
        return False
    return True


def _send_signal(process, sig) -> None:
    try:
        os.killpg(process.pid, sig)
    except ProcessLookupError:
        pass


class ProgramSupervisor(Node):
    def __init__(self):
        super().__init__("ohho_program_supervisor")
        self.declare_parameter("programs_yaml", "")
        self.declare_parameter("sim", False)
        self.declare_parameter("log_dir", "~/.ros/ohho_programs")
        yaml_path = self.get_parameter("programs_yaml").value
        if not yaml_path:
            raise RuntimeError("programs_yaml parameter is required")
        with open(yaml_path, encoding="utf-8") as handle:
            programs = logic.parse_programs(yaml.safe_load(handle))
        self._log_dir = Path(self.get_parameter("log_dir").value).expanduser()
        self._log_dir.mkdir(parents=True, exist_ok=True)
        self.supervisor = logic.Supervisor(
            programs,
            spawn=self._spawn,
            send_signal=_send_signal,
            package_exists=_package_exists,
            sim=bool(self.get_parameter("sim").value),
        )
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status = self.create_publisher(String, STATUS_TOPIC, latched)
        self.create_subscription(String, COMMAND_TOPIC, self._on_command, 10)
        self.create_timer(1.0, self.publish_status)
        self.publish_status()

    def _spawn(self, program_id, command):
        log_path = self._log_dir / f"{program_id}.log"
        with open(log_path, "wb") as log:
            return subprocess.Popen(
                command,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                # Its own group, so a stop reaches every node the launch made.
                start_new_session=True,
            )

    def _graph_nodes(self):
        return set(self.get_node_names())

    def _on_command(self, message):
        parsed = logic.parse_command(message.data)
        if parsed is None:
            self.get_logger().warning("ignored a malformed program command")
            return
        note = self.supervisor.handle(*parsed, now=time.monotonic(), nodes=self._graph_nodes())
        self.get_logger().info(note)
        self.publish_status()

    def publish_status(self):
        now = time.monotonic()
        self.supervisor.tick(now)
        published = {
            name for name, _ in self.get_topic_names_and_types() if self.count_publishers(name)
        }
        document = self.supervisor.status(now=now, nodes=self._graph_nodes(), published=published)
        message = String()
        message.data = json.dumps(document, separators=(",", ":"))
        self._status.publish(message)


def main():
    # Keep the signals here, so children are stopped before the node goes away.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stop = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.append(True))
    node = ProgramSupervisor()
    try:
        while rclpy.ok() and not stop:
            rclpy.spin_once(node, timeout_sec=0.2)
    except ExternalShutdownException:
        pass
    finally:
        # launch gives a node about 15 s before it escalates; finish inside that.
        deadline = time.monotonic() + 8.0
        node.supervisor.stop_all(time.monotonic())
        while node.supervisor.busy() and time.monotonic() < deadline:
            node.supervisor.tick(time.monotonic())
            time.sleep(0.1)
        node.supervisor.kill_all()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
