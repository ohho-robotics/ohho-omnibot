# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Gazebo check: Mind reports what really happened.

Run it with launch_test. One request the robot can do, one it cannot. Mind, the
Autonomy manager, Nav2, MoveIt, the safety gate and both muxes are the real
ones. Where the robot stands comes from Gazebo, not from Mind.
"""

import json
import math
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

import launch_testing
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

sys.path.insert(
    0, str(Path(__file__).resolve().parents[2] / "omnibot_bringup" / "test")
)
import sim_isolation
from sim_isolation import TestSimulatorStopped  # Runs after launch shuts down.

# Before launch and rclpy start: both read the environment.
sim_isolation.isolate("mind", 86)

LATCHED = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
# Wall-clock limit for one request. The simulator may run slower than life.
REQUEST_LIMIT_S = 900.0


def _places():
    """The robot's own places, and one behind the apartment's west wall."""
    share = get_package_share_directory("omnibot_hybrid")
    source = Path(share, "config", "named_locations.yaml")
    places = yaml.safe_load(source.read_text(encoding="utf-8"))
    places["locations"]["attic"] = {"x": -3.43, "y": 0.73, "yaw": 0.0}
    return places


PLACES = _places()


def _launch(package, name, **arguments):
    path = os.path.join(FindPackageShare(package).find(package), "launch", name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def generate_test_description():
    sim_isolation.require_clean_start()
    places = Path(tempfile.mkdtemp(prefix="mind_sim_"), "places.yaml")
    places.write_text(yaml.safe_dump(PLACES), encoding="utf-8")
    return LaunchDescription(
        [
            _launch(
                "omnibot_autonomy", "sim_cup_task.launch.py", places_file=str(places)
            ),
            _launch(
                "omnibot_orchestration",
                "agent.launch.py",
                places_file=str(places),
                use_sim_time="true",
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


def _log(text):
    print(f"EVIDENCE mind {text}", flush=True)


class TestMind(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = node = rclpy.create_node("mind_test")
        self.state, self.said, self.asked, self.at = {}, [], [], None
        node.create_subscription(
            String,
            "/ohho/autonomy/state",
            lambda msg: setattr(self, "state", json.loads(msg.data)),
            LATCHED,
        )
        node.create_subscription(String, "/ai/status", self._on_said, 10)
        node.create_subscription(String, "/ai/response_needed", self._on_asked, 10)
        node.create_subscription(
            Odometry,
            "/odom",
            lambda msg: setattr(self, "at", msg.pose.pose.position),
            10,
        )
        self.goals = node.create_publisher(String, "/agent/goal", 10)
        self.reset = node.create_client(Trigger, "/ohho/estop_reset")

    def tearDown(self):
        self.node.destroy_node()

    def _on_said(self, msg):
        self.said.append(msg.data)
        _log(f"said {msg.data!r} manager={self.state.get('state')}")

    def _on_asked(self, msg):
        self.asked.append(msg.data)
        _log(f"asked {msg.data!r}")

    def wait(self, ready, seconds, label):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if ready():
                return
        self.fail(f"{label}. said={self.said} state={json.dumps(self.state)}")

    def say(self, text):
        _log(f"person {text!r}")
        self.goals.publish(String(data=text))

    def ended(self):
        return [t for t in self.said if t.startswith(("Done.", "Not done.", "Stopped"))]

    def from_kitchen(self):
        kitchen = PLACES["locations"]["kitchen"]
        return math.dist((self.at.x, self.at.y), (kitchen["x"], kitchen["y"]))

    def test_mind_says_what_really_happened(self):
        names = lambda: {n for n, _ in self.node.get_node_names_and_namespaces()}  # noqa: E731
        self.wait(
            lambda: self.at is not None
            and self.state
            and self.reset.service_is_ready()
            and {"agent_node", "move_group", "bt_navigator", "moveit_arm_gate"}
            <= names(),
            300.0,
            "the simulator did not start",
        )
        sim_isolation.assert_single_simulator(self, self.node)
        cleared = self.reset.call_async(Trigger.Request())
        self.wait(cleared.done, 5.0, "the reset did not answer")
        settle = time.monotonic() + 10.0
        self.wait(lambda: time.monotonic() > settle, 20.0, "")

        # 1. Something it can do. "Done" only once the robot is there.
        self.assertGreater(self.from_kitchen(), 1.0)
        self.say("please go to the kitchen")
        self.wait(self.ended, REQUEST_LIMIT_S, "the drive did not end")
        off = self.from_kitchen()
        _log(f"kitchen ended={self.ended()[-1]!r} off_m={off:.3f}")
        self.assertTrue(self.ended()[-1].startswith("Done."), self.ended()[-1])
        self.assertLess(off, 0.35)

        # 2. Something it cannot do. It asks, and then says it is not done.
        self.said.clear()
        self.asked.clear()
        self.say("go to the attic")
        self.wait(lambda: self.asked, REQUEST_LIMIT_S, "a failed drive must be a question")
        self.assertEqual(self.ended(), [])
        self.say("give up")
        self.wait(self.ended, 60.0, "the failure was not reported")
        _log(f"attic ended={self.ended()[-1]!r}")
        self.assertTrue(self.ended()[-1].startswith("Not done."), self.ended()[-1])
        self.assertNotIn(self.state["state"], ("running", "paused"))
