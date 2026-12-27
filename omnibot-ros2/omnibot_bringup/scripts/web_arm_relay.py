#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Feed /arm/joint_commands (what a web page sends) to the sim arm.

Used by sim.launch.py, which has no arm_cmd_mux. sim_teleop.launch.py turns
this off because its mux owns /arm/joint_commands/out.
"""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import Bool  # noqa: E402
from web_arm_logic import ArmRamp  # noqa: E402

JOINT_NAMES = [
    "arm_shoulder_pan",
    "arm_shoulder_lift",
    "arm_elbow_flex",
    "arm_wrist_flex",
    "arm_wrist_roll",
    "arm_gripper",
]


class WebArmRelay(Node):
    def __init__(self):
        super().__init__("web_arm_relay")
        self.declare_parameter("joint_names", JOINT_NAMES)
        self._ramp = ArmRamp(list(self.get_parameter("joint_names").value))
        self._pub = self.create_publisher(JointState, "/arm/joint_commands/out", 10)
        self.create_subscription(
            JointState,
            "/arm/joint_commands",
            lambda msg: self._ramp.on_target(msg.name, msg.position),
            20,
        )
        self.create_subscription(
            JointState,
            "/arm/joint_states",
            lambda msg: self._ramp.on_feedback(msg.name, msg.position),
            10,
        )
        self.create_subscription(
            Bool,
            "/emergency_stop",
            lambda msg: self._ramp.on_emergency_stop(msg.data),
            10,
        )
        self.create_subscription(Bool, "/arm/enable", self._on_enable, 10)
        self.create_timer(0.05, self._tick)

    def _on_enable(self, msg):
        if not msg.data:
            self._ramp.drop()

    def _tick(self):
        positions = self._ramp.step()
        if positions is None:
            return
        command = JointState()
        command.header.stamp = self.get_clock().now().to_msg()
        command.name = self._ramp.joint_names
        command.position = positions
        self._pub.publish(command)


def main(args=None):
    rclpy.init(args=args)
    node = WebArmRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
