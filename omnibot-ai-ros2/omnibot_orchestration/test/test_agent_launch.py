# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""agent.launch.py alone: with no Autonomy manager, Mind must say it failed."""

import os
import time
import unittest

import launch_testing
import rclpy
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from std_msgs.msg import String


def generate_test_description():
    pkg = FindPackageShare("omnibot_orchestration").find("omnibot_orchestration")
    launch_file = os.path.join(pkg, "launch", "agent.launch.py")
    return LaunchDescription(
        [
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(launch_file),
                launch_arguments={"use_sim_time": "false"}.items(),
            ),
            launch_testing.actions.ReadyToTest(),
        ]
    ), {}


class TestAgentLaunch(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("agent_launch_smoke")
        cls.said = []
        cls.node.create_subscription(
            String, "/ai/status", lambda msg: cls.said.append(msg.data), 10
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_a_goal_nothing_can_run_is_reported_as_not_done(self):
        pub = self.node.create_publisher(String, "/agent/goal", 10)
        deadline = time.time() + 40.0
        while pub.get_subscription_count() == 0 and time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.2)
        pub.publish(String(data="go to the kitchen"))
        while time.time() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.2)
            if any(text.startswith("Not done.") for text in self.said):
                break
        self.assertIn("Heard: go to the kitchen", self.said)
        self.assertIn("The Autonomy manager is not running", self.said[-1])


@launch_testing.post_shutdown_test()
class TestAgentLaunchShutdown(unittest.TestCase):
    def test_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
