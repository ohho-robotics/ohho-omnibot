# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Headless Gazebo run of the mixed mission with reference_linear.

Skipped unless OMNIBOT_MISSION_SIM=1. It checks that every subtask emits an
event, each nav subtask ends with a reason, the VLA subtask ends in a
terminal status, a replan request is published exactly when a subtask
fails, and control finishes in teleop with the policy disabled.
"""

from __future__ import annotations

import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import pytest

_SIM = os.environ.get("OMNIBOT_MISSION_SIM") == "1"
pytestmark = pytest.mark.skipif(
    not _SIM,
    reason="Gazebo mixed-mission test runs only when OMNIBOT_MISSION_SIM=1.",
)

_PKG_DIR = Path(__file__).resolve().parents[1]
_REPO = _PKG_DIR.parents[1]
if str(_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_PKG_DIR))

from omnibot_lerobot.sim_mission_log import validate_mission_log  # noqa: E402

if _SIM:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, String
else:
    rclpy = None
    Node = object
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None
    Bool = String = object

_TERMINAL = {"done", "failed", "skipped"}


def _env(output_dir: Path) -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_LOCALHOST_ONLY"] = "1"
    domain = env.get("ROS_DOMAIN_ID", "")
    try:
        domain_id = int(domain)
    except ValueError:
        domain_id = -1
    if domain != str(domain_id) or domain_id < 0 or domain_id > 232 or domain_id == 30:
        env["ROS_DOMAIN_ID"] = "158"
    env.pop("OHHO_ARM_HARDWARE", None)
    env.pop("CYCLONEDDS_URI", None)
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["GALLIUM_DRIVER"] = "llvmpipe"
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["MESA_GL_VERSION_OVERRIDE"] = "3.3"
    env["PYTHONUNBUFFERED"] = "1"
    engines = str(_REPO / "omnibot-ai-engines")
    env["OMNIBOT_AI_ENGINES"] = engines
    previous = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = engines if not previous else engines + os.pathsep + previous
    env["OMNIBOT_MISSION_DIR"] = str(output_dir)
    return env


class _Observer(Node):
    def __init__(self) -> None:
        super().__init__("sim_mission_observer")
        self.events = []
        self.replans = []
        self.control_mode = ""
        self.enabled = None
        latched = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(String, "/ohho/mission/events", self._event, latched)
        self.create_subscription(String, "/ohho/mission/replan", self._replan, latched)
        self.create_subscription(String, "/control_mode/active", self._control, 10)
        self.create_subscription(Bool, "/policy/enable", self._enable, 10)

    def _event(self, msg: String) -> None:
        self.events.append(json.loads(msg.data))

    def _replan(self, msg: String) -> None:
        self.replans.append(json.loads(msg.data))

    def _control(self, msg: String) -> None:
        self.control_mode = msg.data.strip().lower()

    def _enable(self, msg: Bool) -> None:
        self.enabled = bool(msg.data)


def _stop(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except OSError:
        proc.terminate()
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            proc.kill()
        proc.wait(timeout=15)


def test_reference_linear_mixed_mission():
    if shutil.which("ros2") is None or shutil.which("gz") is None:
        pytest.skip("ros2 and gz are required")

    output = Path(tempfile.mkdtemp(prefix="ohh588-mission-"))
    env = _env(output)
    os.environ.update(env)
    log_path = output / "launch.log"
    cmd = [
        "ros2",
        "launch",
        "omnibot_lerobot",
        "sim_mixed_task.launch.py",
        "run_mission:=true",
        "model_type:=reference_linear",
        "checkpoint:=reference_linear",
        "device:=cpu",
        "nav_timeout_s:=25",
        "vla_timeout_s:=8",
        "ready_timeout_s:=300",
        "pick_place_seed:=588",
        f"output_dir:={output}",
        "use_sim_time:=true",
        "gui:=false",
    ]
    log_handle = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        cmd,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    rclpy.init()
    node = _Observer()
    json_path = output / "sim_mission_run.json"
    deadline = time.monotonic() + 2700.0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if json_path.is_file() and proc.poll() is not None:
                break
        else:
            tail = ""
            if log_path.is_file():
                lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
                tail = "\n".join(lines[-80:])
            pytest.fail(f"mission log was not written within 2700s\n{tail}")
        for _ in range(40):
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        _stop(proc)
        log_handle.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    assert json_path.is_file(), log_path.read_text(encoding="utf-8", errors="replace")[-4000:]
    document = json.loads(json_path.read_text(encoding="utf-8"))
    errors = validate_mission_log(document)
    assert errors == [], errors
    assert document["sim_only"] is True
    graph_ids = [task["id"] for task in document["graph"]["subtasks"]]
    assert graph_ids
    for task_id in graph_ids:
        mine = [event for event in document["events"] if event["subtaskId"] == task_id]
        assert mine, task_id
        assert mine[-1]["status"] in _TERMINAL
    nav_rows = [row for row in document["subtasks"] if row["backend"] == "nav2"]
    assert nav_rows
    for row in nav_rows:
        assert row["status"] in _TERMINAL
        assert row["reason"]
    vla_rows = [row for row in document["subtasks"] if row["backend"] == "vla"]
    assert len(vla_rows) == 1
    assert vla_rows[0]["status"] in _TERMINAL
    failed = [row["id"] for row in document["subtasks"] if row["status"] == "failed"]
    replans = document["replan_events"]
    if failed:
        assert [item["failedSubtaskId"] for item in replans] == failed
        assert all(item["type"] == "replan_request" for item in replans)
    else:
        assert replans == []
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert document["handback_confirmed"] is True
    assert node.control_mode == "teleop"
    assert node.enabled is False
    assert node.events, "no /ohho/mission/events received"
    print(
        "EVIDENCE mission "
        + " ".join(f"{row['id']}={row['status']}" for row in document["subtasks"])
        + f" replans={len(replans)} mode={node.control_mode}",
        flush=True,
    )
