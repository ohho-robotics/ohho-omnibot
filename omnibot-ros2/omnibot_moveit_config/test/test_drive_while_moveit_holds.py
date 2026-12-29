# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Gazebo check: a person drives the base while MoveIt holds the arm.

Runs only in the sim-smoke job (OMNIBOT_SIM_SMOKE=1). Everything goes through
the same path as on the robot: control tickets, teleop_safety, both muxes and
the MoveIt arm gate. It also checks that a second person cannot interfere, can
take over, and can always stop the robot.
"""

import json
import math
import os
import sys
import time
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import launch_testing
import rclpy
from controller_manager_msgs.srv import ListControllers
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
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
sim_isolation.isolate("drive_while_moveit_holds", 84)

CONTROLLERS = (
    "joint_state_broadcaster",
    "arm_joint_trajectory_controller",
    "gripper_controller",
)
LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
HOLD_TOLERANCE_RAD = 0.10
# stream_gate.SLOW_MAX_LINEAR plus room for the odometry average.
SLOW_LIMIT = 0.10 + 0.03


def _include(package, name, **arguments):
    share = FindPackageShare(package).find(package)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
        launch_arguments=arguments.items(),
    )


def generate_test_description():
    sim_isolation.require_clean_start()
    return LaunchDescription(
        [
            _include(
                "omnibot_bringup",
                "sim_teleop.launch.py",
                world="flat",
                gui="false",
                drive="planar",
                rosbridge="false",
            ),
            _include(
                "omnibot_moveit_config",
                "move_group.launch.py",
                use_sim_time="true",
                fixed_base="false",
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


def _log(text):
    print(f"EVIDENCE separate_control {text}", flush=True)


class Person:
    """One client of /ohho/control/request and /ohho/control/command."""

    def __init__(self, test, client):
        self.test = test
        self.client = client
        self.seq = 0
        self.ticket = None

    def ask(self, action):
        body = {"action": action, "client": self.client, "name": self.client}
        self.test.requests.publish(String(data=json.dumps(body)))

    def claim(self, action="claim"):
        self.ask(action)
        self.test.wait(
            lambda: self.test.control.get("client") == self.client,
            5.0,
            f"{self.client} did not get control",
        )
        self.ticket = self.test.control["ticket"]

    def send(self, **fields):
        self.seq += 1
        body = {"client": self.client, "ticket": self.ticket, "seq": self.seq}
        self.test.commands.publish(String(data=json.dumps({**body, **fields})))


class TestDriveWhileMoveItHolds(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = node = rclpy.create_node("separate_control_test")
        self.odom = None
        self.joints = {}
        self.control = {}
        self.text = {}
        self.arm_out = 0
        node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        node.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        node.create_subscription(
            JointState, "/arm/joint_commands/out", self._on_arm_out, 10
        )
        node.create_subscription(
            String, "/ohho/control/state", self._on_control, LATCHED
        )
        for topic in (
            "/control_mode/active",
            "/arm/control_mode/active",
            "/base/limit/active",
        ):
            node.create_subscription(
                String,
                topic,
                lambda msg, topic=topic: self.text.__setitem__(topic, msg.data),
                10,
            )
        self.requests = node.create_publisher(String, "/ohho/control/request", 10)
        self.commands = node.create_publisher(String, "/ohho/control/command", 10)
        self.open_mode = node.create_publisher(String, "/control_mode", 10)
        self.stop = node.create_publisher(Bool, "/emergency_stop", 10)
        self.reset = node.create_client(Trigger, "/ohho/estop_reset")
        self.move = ActionClient(node, MoveGroup, "move_action")
        share = FindPackageShare("omnibot_moveit_config").find("omnibot_moveit_config")
        srdf = ET.parse(os.path.join(share, "config", "mecanum_bot.srdf")).getroot()
        self.poses = {
            state.get("name"): {
                joint.get("name"): float(joint.get("value")) for joint in state
            }
            for state in srdf.findall("group_state")
        }

    def tearDown(self):
        self.node.destroy_node()

    def _on_odom(self, msg):
        self.odom = msg

    def _on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def _on_arm_out(self, _msg):
        self.arm_out += 1

    def _on_control(self, msg):
        self.control = json.loads(msg.data)

    # ── Helpers ───────────────────────────────────────────────────────────────

    def wait(self, ready, seconds, label, each=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if each is not None:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.03)
            if ready():
                return
        self.fail(f"{label} (modes={self.text} control={self.control})")

    def spin_for(self, seconds, each=None):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if each is not None:
                each()
            rclpy.spin_once(self.node, timeout_sec=0.03)

    def position(self):
        point = self.odom.pose.pose.position
        return point.x, point.y

    def speed(self):
        linear = self.odom.twist.twist.linear
        return math.hypot(linear.x, linear.y)

    def arm_error(self, pose):
        return max(
            abs(self.joints[name] - value) for name, value in self.poses[pose].items()
        )

    def wait_mode(self, topic, value):
        self.wait(lambda: self.text.get(topic) == value, 5.0, f"{topic} is not {value}")

    def start_move(self, pose, group="arm"):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = group
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnect"
        request.num_planning_attempts = 3
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = 0.3
        request.max_acceleration_scaling_factor = 0.3
        request.start_state.is_diff = True
        constraints = Constraints()
        for name, value in self.poses[pose].items():
            constraints.joint_constraints.append(
                JointConstraint(
                    joint_name=name,
                    position=value,
                    tolerance_above=0.01,
                    tolerance_below=0.01,
                    weight=1.0,
                )
            )
        request.goal_constraints.append(constraints)
        sent = self.move.send_goal_async(goal)
        self.wait(sent.done, 20.0, "MoveIt did not answer")
        self.assertTrue(sent.result().accepted, "MoveIt refused the goal")
        return sent.result().get_result_async()

    def wait_controllers(self):
        """Ask the controller manager itself. The ros2 command line can hang."""
        client = self.node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        deadline = time.monotonic() + 150.0
        states = {}
        while time.monotonic() < deadline:
            if client.wait_for_service(timeout_sec=1.0):
                asked = client.call_async(ListControllers.Request())
                rclpy.spin_until_future_complete(self.node, asked, timeout_sec=5.0)
                if asked.done():
                    states = {c.name: c.state for c in asked.result().controller}
                if all(states.get(name) == "active" for name in CONTROLLERS):
                    return
            self.spin_for(0.5)
        self.fail(f"controllers are not active: {states}")

    # ── The check ─────────────────────────────────────────────────────────────

    def test_drive_the_base_while_moveit_holds_the_arm(self):
        self.wait_controllers()
        self.wait(
            lambda: self.odom is not None
            and all(name in self.joints for name in self.poses["carry"])
            and self.move.server_is_ready()
            and self.reset.service_is_ready(),
            90.0,
            "simulator, MoveIt or the safety gate did not start",
        )
        sim_isolation.assert_single_simulator(self, self.node)
        cleared = self.reset.call_async(Trigger.Request())
        self.wait(cleared.done, 5.0, "reset did not answer")
        self.assertTrue(cleared.result().success, cleared.result().message)

        # MoveIt may not touch the arm until the arm is given to it.
        sent_before = self.arm_out
        refused = self.start_move("carry")
        self.wait(refused.done, 60.0, "MoveIt did not report the refusal")
        code = refused.result().result.error_code.val
        _log(f"refused_without_mode code={code} arm_commands={self.arm_out - sent_before}")
        self.assertNotEqual(code, MoveItErrorCodes.SUCCESS)
        self.assertEqual(self.arm_out, sent_before)

        # One person takes control. Others cannot claim it or change modes.
        driver, watcher = Person(self, "driver"), Person(self, "watcher")
        driver.claim()
        # Each mux learns this on its own. A mode message that overtakes it
        # counts as sent before the claim.
        self.spin_for(0.5, each=driver.send)
        watcher.ask("claim")
        self.open_mode.publish(String(data="nav2"))
        watcher.ticket = driver.ticket
        watcher.send(base="nav2")
        self.spin_for(1.5, each=driver.send)
        _log(f"others_ignored control={self.control['client']} modes={self.text}")
        self.assertEqual(self.control["client"], "driver")
        self.assertEqual(self.text["/control_mode/active"], "teleop")

        driver.send(arm="moveit")
        self.wait_mode("/arm/control_mode/active", "moveit")
        self.assertEqual(self.text["/control_mode/active"], "teleop")

        # While MoveIt moves the arm the base is locked, though the driver pushes.
        self.assertGreater(self.arm_error("carry"), 0.5)
        moving = self.start_move("carry")
        locked_from = None
        locked_drift = 0.0
        deadline = time.monotonic() + 90.0
        while not moving.done() and time.monotonic() < deadline:
            if self.text.get("/base/limit/active") == "locked":
                locked_from = locked_from or self.position()
                locked_drift = max(
                    locked_drift, math.dist(locked_from, self.position())
                )
                driver.send(twist=[0.2, 0.0, 0.0])
            else:
                driver.send(twist=[0.0, 0.0, 0.0])
            rclpy.spin_once(self.node, timeout_sec=0.03)
        self.assertTrue(moving.done(), "MoveIt did not finish")
        code = moving.result().result.error_code.val
        _log(
            f"arm_to_carry code={code} error_rad={self.arm_error('carry'):.3f} "
            f"joints={ {n: round(self.joints[n], 3) for n in self.poses['carry']} } "
            f"locked={locked_from is not None} base_drift_m={locked_drift:.4f}"
        )
        self.assertEqual(code, MoveItErrorCodes.SUCCESS)
        self.assertIsNotNone(locked_from, "the base was never locked")
        self.assertLess(locked_drift, 0.02)

        # The gripper has its own action. The arm must not move with it.
        opening = self.start_move("gripper_open", group="gripper")
        self.wait(opening.done, 60.0, "the gripper did not finish", each=driver.send)
        code = opening.result().result.error_code.val
        _log(
            f"gripper_open code={code} error_rad={self.arm_error('gripper_open'):.3f} "
            f"arm_error_rad={self.arm_error('carry'):.3f}"
        )
        self.assertEqual(code, MoveItErrorCodes.SUCCESS)
        self.assertLess(self.arm_error("gripper_open"), HOLD_TOLERANCE_RAD)
        self.assertLess(self.arm_error("carry"), HOLD_TOLERANCE_RAD)

        # The point of this step: drive while MoveIt holds the arm.
        start = self.position()
        worst_arm = top_speed = 0.0
        deadline = time.monotonic() + 60.0
        while time.monotonic() < deadline:
            driver.send(twist=[0.2, 0.0, 0.0])
            rclpy.spin_once(self.node, timeout_sec=0.03)
            worst_arm = max(worst_arm, self.arm_error("carry"))
            top_speed = max(top_speed, self.speed())
            if math.dist(start, self.position()) >= 0.40:
                break
        driven = math.dist(start, self.position())
        _log(
            f"drive_while_holding driven_m={driven:.3f} top_speed={top_speed:.3f} "
            f"worst_arm_error_rad={worst_arm:.3f} modes={self.text}"
        )
        self.assertGreaterEqual(driven, 0.40)
        self.assertLess(worst_arm, HOLD_TOLERANCE_RAD)
        self.assertLess(top_speed, SLOW_LIMIT)
        self.assertEqual(self.text["/arm/control_mode/active"], "moveit")
        self.assertEqual(self.text["/control_mode/active"], "teleop")
        self.assertEqual(self.text["/base/limit/active"], "slow")

        # Someone else takes over. The old driver keeps pushing and is ignored.
        watcher.claim("take")
        self.wait(
            lambda: self.speed() < 0.01,
            2.0,
            "the base kept moving after the take-over",
            each=lambda: driver.send(twist=[0.2, 0.0, 0.0]),
        )
        at_rest = self.position()
        self.spin_for(1.5, each=lambda: driver.send(twist=[0.2, 0.0, 0.0]))
        drift = math.dist(at_rest, self.position())
        _log(f"take_over old_driver_moved_m={drift:.4f}")
        self.assertLess(drift, 0.02)
        self.assertEqual(self.text["/arm/control_mode/active"], "moveit")

        # Anyone can stop, also without control, and in the middle of a move.
        moving = self.start_move("home")
        self.wait(
            lambda: self.arm_error("carry") > 0.3,
            60.0,
            "the arm did not start moving",
            each=watcher.send,
        )
        self.stop.publish(Bool(data=True))
        self.wait_mode("/arm/control_mode/active", "teleop")
        self.wait(moving.done, 10.0, "MoveIt kept running after the stop")
        code = moving.result().result.error_code.val
        self.stop.publish(Bool(data=False))
        self.spin_for(0.5)
        sent_before = self.arm_out
        stopped_at, arm_at = self.position(), dict(self.joints)
        watcher.send(arm="moveit")
        self.spin_for(2.0, each=lambda: watcher.send(twist=[0.2, 0.0, 0.0]))
        base_drift = math.dist(stopped_at, self.position())
        arm_drift = max(
            abs(self.joints[name] - arm_at[name]) for name in self.poses["carry"]
        )
        _log(
            f"stopped_mid_move code={code} base_moved_m={base_drift:.4f} "
            f"arm_moved_rad={arm_drift:.4f} home_error_rad={self.arm_error('home'):.3f} "
            f"arm_commands={self.arm_out - sent_before}"
        )
        self.assertNotEqual(code, MoveItErrorCodes.SUCCESS)
        self.assertGreater(self.arm_error("home"), 0.3, "the arm finished its move")
        self.assertLess(base_drift, 0.02)
        self.assertLess(arm_drift, 0.05)
        self.assertEqual(self.arm_out, sent_before)
        self.assertEqual(self.text["/arm/control_mode/active"], "teleop")
