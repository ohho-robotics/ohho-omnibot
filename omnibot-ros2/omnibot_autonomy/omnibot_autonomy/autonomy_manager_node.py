#!/usr/bin/env python3
"""Runs a task on the base and the arm, and says what it does and why.

The rules are in ``manager.py`` and ``methods.py``. This node connects them.

  Commands, as text starting with ``autonomy``:
    /mission/command         ← while nobody is in control
    /ohho/control/grant      ← from the person in control, as "mission"
    /mission/cancel          ← ends the task, open to everyone

    autonomy start <plan>    a plan by name, from the plan folder
    autonomy run <json>      a plan in the message (ohho.taskgraph/v1)
    autonomy pause | resume | skip | retry | done | end
    autonomy take base|arm   hand driving for one part, "give" returns it
    autonomy use base|arm <method>
    autonomy pick base|arm auto|ask|choose
    autonomy link finish|stop|carry_on
    autonomy failure ask|end

  Output:
    /ohho/autonomy/state     latched JSON (ohho.autonomy/v1), at least 1 Hz
    /ohho/autonomy/log       latched JSON lines: every choice, change and reason

Without ``simulation:=true`` a method runs only when it is listed in
``proven_methods``. That list is empty until Proof can test a method.
"""

import json
import os
import time
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from omnibot_autonomy.manager import AutonomyManager, Refused
from omnibot_autonomy.methods import BY_KEY
from omnibot_autonomy.plan import PlanError, read_plan
from omnibot_autonomy.robot import LATCHED, Robot, read_named_poses
from omnibot_hybrid.control_grant import TOPIC_CONTROL_GRANT, parse_grant
from omnibot_hybrid.stop_latch import TOPIC_SAFETY_STATE, StopLatch
from omnibot_lerobot.sim_mission_runner import NavPose

TICK_S = 0.05
STATE_S = 1.0
PREFIX = "autonomy"


def _places(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))["locations"]
    return {
        name: NavPose(
            name, float(at["x"]), float(at["y"]), float(at.get("yaw", 0.0)), "map"
        )
        for name, at in data.items()
    }


class AutonomyManagerNode(Node):
    def __init__(self):
        super().__init__("autonomy_manager")
        share = get_package_share_directory
        simulation = self.declare_parameter("simulation", False).value
        proven = self.declare_parameter("proven_methods", [""]).value
        self._plans = Path(
            self.declare_parameter(
                "plan_folder", os.path.join(share("omnibot_autonomy"), "config", "plans")
            ).value
        )
        places = self.declare_parameter(
            "places_file",
            os.path.join(share("omnibot_hybrid"), "config", "named_locations.yaml"),
        ).value
        if simulation:
            if os.environ.get("OHHO_ARM_HARDWARE"):
                raise RuntimeError("simulation is true but OHHO_ARM_HARDWARE is set")
            if not self.get_parameter("use_sim_time").value:
                raise RuntimeError("simulation needs use_sim_time")
        unknown = {key for key in proven if key} - set(BY_KEY)
        if unknown:
            raise RuntimeError(f"unknown proven_methods: {sorted(unknown)}")
        self._places = _places(places)
        srdf = os.path.join(
            share("omnibot_moveit_config"), "config", "mecanum_bot.srdf"
        )
        self._log_pub = self.create_publisher(
            String,
            "/ohho/autonomy/log",
            QoSProfile(
                depth=100,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self._state_pub = self.create_publisher(String, "/ohho/autonomy/state", LATCHED)
        self._robot = Robot(
            self,
            read_named_poses(Path(srdf).read_text(encoding="utf-8")),
            simulation,
            [key for key in proven if key],
        )
        self._manager = AutonomyManager(
            self._robot, clock=self._robot.now, on_log=self._on_log
        )
        self._stop = StopLatch()
        self._published = ("", 0.0)

        self.create_subscription(String, "/mission/command", self._on_command, 10)
        self.create_subscription(String, TOPIC_CONTROL_GRANT, self._on_grant, 10)
        self.create_subscription(String, "/mission/cancel", self._on_cancel, 10)
        self.create_subscription(
            Bool,
            "/emergency_stop",
            lambda msg: self._stopped(self._stop.on_emergency_stop(bool(msg.data))),
            10,
        )
        self.create_subscription(
            String,
            TOPIC_SAFETY_STATE,
            lambda msg: self._stopped(self._stop.on_safety_state(msg.data)),
            LATCHED,
        )
        self.create_timer(TICK_S, self._tick)
        self.get_logger().info(
            f"Autonomy manager ready. Plans: {', '.join(self._plan_names()) or 'none'}."
        )

    # ── Commands ──────────────────────────────────────────────────────────────

    def _plan_names(self):
        return sorted(path.stem for path in self._plans.glob("*.json"))

    def _on_command(self, msg):
        if not self._robot.control.held:
            self._accept(msg.data)

    def _on_grant(self, msg):
        text = parse_grant(msg.data).get("mission")
        if text is not None:
            self._accept(text)

    def _on_cancel(self, _msg):
        if self._manager.active:
            self._manager.end("Cancelled")

    def _accept(self, text):
        words = text.split(maxsplit=2)
        if not words or words[0] != PREFIX:
            return
        try:
            if len(words) == 3 and words[1] in ("start", "run"):
                self._start(words[1], words[2])
            else:
                self._manager.command(text.split()[1:])
        except (Refused, PlanError) as exc:
            self._on_log({"kind": "refused", "text": f"Not done: {exc}"})

    def _start(self, verb, what):
        if self._robot.busy_elsewhere():
            raise Refused("the mission planner is moving the robot")
        name, source = "plan", what
        if verb == "start":
            name = what.strip()
            if name not in self._plan_names():
                raise Refused(f'there is no plan "{name}"')
            source = self._plans / f"{name}.json"
        steps = read_plan(source, self._places)
        self._manager.start(name, steps)
        self._robot.surfaces = [
            step.params["surface"] for step in steps if "surface" in step.params
        ]

    # ── The loop ──────────────────────────────────────────────────────────────

    def _stopped(self, _rising):
        self._manager.on_stop(self._stop.latched)

    def _tick(self):
        manager = self._manager
        manager.on_stop(self._stop.latched)
        manager.on_person(self._robot.control.held)
        if manager.state == "running":
            for part, mode in self._robot.watch_modes().items():
                self._someone_changed(part, mode)
        manager.tick()
        self._publish()

    def _someone_changed(self, part, mode):
        """A person used the mode buttons during a task. The person wins."""
        if self._manager.state != "running":
            return
        if mode in ("teleop", "xbox"):
            self._manager.take(part)
        else:
            self._manager.pause(f"Someone set the {part} mode to {mode}")

    # ── Reporting ─────────────────────────────────────────────────────────────

    def _on_log(self, entry):
        self.get_logger().info(
            " ".join(
                str(entry[key])
                for key in ("kind", "part", "step", "method", "text")
                if entry.get(key)
            )
        )
        self._log_pub.publish(String(data=json.dumps(entry)))

    def _publish(self):
        state = self._manager.snapshot()
        # Real time: a slow simulator must not look like a lost robot.
        now = time.monotonic()
        key = json.dumps(state, sort_keys=True)
        if key == self._published[0] and now - self._published[1] < STATE_S:
            return
        self._published = (key, now)
        state.update(self._robot.report(), plans=self._plan_names())
        self._state_pub.publish(String(data=json.dumps(state)))


def main(args=None):
    rclpy.init(args=args)
    node = AutonomyManagerNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
