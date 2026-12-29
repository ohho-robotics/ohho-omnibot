# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Gazebo check: fetch a cup, and recover when the first method fails.

Run it with launch_test. The file name keeps pytest and colcon from starting a
simulator (.github/workflows/sim-autonomy.yml runs it in CI). Nav2, MoveIt, the safety gate and both
muxes are the real ones. A stand-in policy, inside this test, closes the
gripper on air, so the first try at picking up the cup fails. Where the cup
really is comes from Gazebo.
"""

import json
import math
import os
import sys
import time
import unittest
from pathlib import Path

import launch_testing
import rclpy
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

sys.path.insert(
    0, str(Path(__file__).resolve().parents[2] / "omnibot_bringup" / "test")
)
import sim_isolation
from sim_isolation import TestSimulatorStopped  # Runs after launch shuts down.

# Before launch and rclpy start: both read the environment.
sim_isolation.isolate("cup_task", 85)

LATCHED = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
DESK_STAND = (2.55, -0.05)
STAND_TOP = 0.28
CUP_HALF = 0.035
# The arm places within 1 cm of where the robot thinks the spot is. Where it
# thinks it is comes from Nav2 on a map with 5 cm cells, up to 6 cm off here.
PLACED_WITHIN_M = 0.10
# Wall-clock limit for the whole task. The simulator may run slower than life.
TASK_LIMIT_S = 1500.0


def generate_test_description():
    sim_isolation.require_clean_start()
    share = FindPackageShare("omnibot_autonomy").find("omnibot_autonomy")
    launch = os.path.join(share, "launch", "sim_cup_task.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(launch)),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


def _log(text):
    print(f"EVIDENCE cup_task {text}", flush=True)


class MissingPolicy:
    """Stands in for a learned policy that grabs beside the cup.

    It knows nothing else, so it is unloaded once it has failed.
    """

    def __init__(self, node, joints):
        self._node, self._joints = node, joints
        self.enabled_at = None
        self.runs = 0
        self.loaded = True
        self._runtime = node.create_publisher(String, "/policy/runtime", LATCHED)
        self._moves = node.create_publisher(
            JointState, "/arm/joint_commands/policy", 10
        )
        node.create_subscription(Bool, "/policy/enable", self._on_enable, 10)
        node.create_timer(1.0, self._report)
        node.create_timer(0.05, self._move)

    def _report(self):
        body = {"model_type": "act", "loaded": self.loaded, "stand_in": True}
        self._runtime.publish(String(data=json.dumps(body)))

    def _seconds(self):
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_enable(self, msg):
        if msg.data and self.enabled_at is None:
            self.enabled_at, self.runs = self._seconds(), self.runs + 1
            self._arm = dict(self._joints)
        elif not msg.data and self.enabled_at is not None:
            self.enabled_at, self.loaded = None, False

    def _move(self):
        if self.enabled_at is None:
            return
        gripper = 0.8 if self._seconds() - self.enabled_at < 3.0 else -0.1
        target = {**self._arm, "arm_gripper": gripper}
        self._moves.publish(
            JointState(name=list(target), position=list(target.values()))
        )


class TestCupTask(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = node = rclpy.create_node(
            "cup_task_test", parameter_overrides=[Parameter("use_sim_time", value=True)]
        )
        self.state, self.log, self.joints = {}, [], {}
        self.world = {}
        node.create_subscription(
            String,
            "/ohho/autonomy/state",
            lambda msg: setattr(self, "state", json.loads(msg.data)),
            LATCHED,
        )
        node.create_subscription(String, "/ohho/autonomy/log", self._on_log, LATCHED)
        node.create_subscription(
            JointState,
            "/arm/joint_states",
            lambda msg: self.joints.update(zip(msg.name, msg.position)),
            10,
        )
        for name, topic in (("cup", "/ohho/sim/object"), ("omnibot", "/odom")):
            node.create_subscription(
                Odometry,
                topic,
                lambda msg, name=name: self.world.update({name: msg.pose.pose}),
                10,
            )
        self.commands = node.create_publisher(String, "/mission/command", 10)
        self.stop = node.create_publisher(Bool, "/emergency_stop", 10)
        self.arm_power = node.create_publisher(Bool, "/arm/enable", 10)
        self.reset = node.create_client(Trigger, "/ohho/estop_reset")
        self.policy = MissingPolicy(node, self.joints)

    def tearDown(self):
        self.node.destroy_node()

    def _on_log(self, msg):
        entry = json.loads(msg.data)
        self.log.append(entry)
        _log("log " + " | ".join(str(v) for k, v in entry.items() if v and k != "time"))

    # ── Helpers ───────────────────────────────────────────────────────────────

    def wait(self, ready, seconds, label, each=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if each is not None:
                each()
            if ready():
                return
        self.fail(f"{label}. state={json.dumps(self.state)}")

    def spin_for(self, seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def step(self, name):
        found = [s for s in self.state.get("steps", []) if s["id"] == name]
        return found[0] if found else {}

    def cup(self):
        at = self.world["cup"].position
        return at.x, at.y, at.z

    def robot(self):
        at = self.world["omnibot"].position
        return at.x, at.y

    def upright(self):
        """Cosine of the cup's tilt."""
        q = self.world["cup"].orientation
        return 1.0 - 2.0 * (q.x**2 + q.y**2)

    def reset_stop(self):
        cleared = self.reset.call_async(Trigger.Request())
        self.wait(cleared.done, 5.0, "the reset did not answer")
        self.assertTrue(cleared.result().success, cleared.result().message)

    def command(self, text):
        self.commands.publish(String(data=f"autonomy {text}"))

    def no_question(self):
        """Fail at once when the manager needs a person."""
        question = self.state.get("question")
        self.assertIsNone(question, f"the manager asked: {question}")

    # ── The check ─────────────────────────────────────────────────────────────

    def test_the_cup_task_recovers_from_a_failed_pick(self):
        self.wait(
            lambda: self.state.get("plans") == ["cup"]
            and {"cup", "omnibot"} <= set(self.world)
            and self.joints
            and self.state.get("object_tracked")
            and self.reset.service_is_ready(),
            240.0,
            "the simulator did not start",
        )
        sim_isolation.assert_single_simulator(self, self.node)
        # MoveIt and Nav2 come up later than the robot.
        names = lambda: {n for n, _ in self.node.get_node_names_and_namespaces()}  # noqa: E731
        self.wait(
            lambda: {"move_group", "bt_navigator", "moveit_arm_gate"} <= names(),
            120.0,
            "Nav2 or MoveIt did not start",
        )
        self.reset_stop()
        self.spin_for(5.0)
        started = time.monotonic()
        at_start = self.cup()
        _log(f"cup_at_start {[round(v, 3) for v in at_start]}")
        self.command("start cup")
        self.wait(lambda: self.state.get("state") == "running", 10.0, "it did not start")

        # 1. Drive to the kitchen with the arm folded. Stop half way.
        self.wait(
            lambda: math.hypot(*self.robot()) > 0.4,
            TASK_LIMIT_S,
            "the base did not leave",
            self.no_question,
        )
        self.stop.publish(Bool(data=True))
        self.wait(lambda: self.state["state"] == "paused", 5.0, "a stop must pause it")
        self.spin_for(1.0)
        stopped_at = self.robot()
        self.stop.publish(Bool(data=False))
        self.spin_for(0.5)
        self.reset_stop()
        self.spin_for(4.0)
        crept = math.dist(stopped_at, self.robot())
        _log(f"after_reset state={self.state['state']} moved_m={crept:.4f}")
        self.assertEqual(self.state["state"], "paused", "the reset must not resume it")
        self.assertLess(crept, 0.02)
        # A stop also cuts the arm's motor power. A person switches it back on.
        self.command("resume")
        self.spin_for(1.0)
        self.assertEqual(self.state["state"], "paused", "the arm motors are still off")
        self.arm_power.publish(Bool(data=True))
        self.wait(lambda: self.state["arm_power"], 5.0, "the arm motors stayed off")
        self.command("resume")

        # 2. The first method misses. The next one gets the cup.
        self.wait(
            # The log arrives on its own topic, so wait for that one.
            lambda: any(
                e["kind"] == "done" and e.get("step") == "pick-cup" for e in self.log
            ),
            TASK_LIMIT_S,
            "the cup was not picked up",
            self.no_question,
        )
        picks = [e for e in self.log if e.get("step") == "pick-cup"]
        _log(f"pick {[(e['kind'], e['method'], e['text']) for e in picks]}")
        self.assertEqual(self.policy.runs, 1, "the policy was not tried exactly once")
        self.assertEqual(
            [(e["kind"], e["method"]) for e in picks],
            [
                ("choice", "policy"),
                ("failed", "policy"),
                ("choice", "moveit"),
                ("done", "moveit"),
            ],
        )
        self.assertIn("closed on nothing", picks[1]["text"])
        self.assertGreater(self.cup()[2], at_start[2] + 0.03, "the cup was not lifted")

        # 3. Base and arm together: drive to the desk and keep the cup level.
        tilt = [1.0]
        together = []

        def watch():
            self.no_question()
            if self.step("drive-desk").get("state") == "running":
                tilt.append(self.upright())
                lanes = self.state["lanes"]
                together.append(lanes["arm"]["step"] == "keep-level")

        self.wait(
            lambda: self.step("drive-desk").get("state") == "done",
            TASK_LIMIT_S,
            "the cup did not get to the desk",
            watch,
        )
        worst = math.degrees(math.acos(max(-1.0, min(1.0, min(tilt)))))
        _log(f"drive_with_cup worst_tilt_deg={worst:.1f} samples={len(tilt)}")
        self.assertTrue(together and all(together), "the arm did not hold the cup")
        self.assertLess(worst, 15.0, "the cup tipped on the way")

        # 4. Put it down.
        self.wait(
            lambda: self.state["state"] not in ("running", "paused"),
            TASK_LIMIT_S,
            "the task did not end",
            self.no_question,
        )
        self.spin_for(2.0)
        x, y, z = self.cup()
        side = math.hypot(x - DESK_STAND[0], y - DESK_STAND[1])
        _log(
            f"finished state={self.state['state']} cup={x:.3f},{y:.3f},{z:.3f} "
            f"off_target_m={side:.3f} upright={self.upright():.3f} "
            f"wall_s={time.monotonic() - started:.0f}"
        )
        self.assertEqual(self.state["state"], "done", self.state["reason"])
        placed = [e["text"] for e in self.log if e.get("step") == "place-cup"]
        self.assertIn("no policy is loaded", placed[0])
        self.assertLess(side, PLACED_WITHIN_M)
        self.assertAlmostEqual(z, STAND_TOP + CUP_HALF, delta=0.02)
        self.assertGreater(self.upright(), 0.95)
