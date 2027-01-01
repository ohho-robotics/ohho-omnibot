#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Simulation only: tell the RL arm policy where the cube and the bin are.

The poses are Gazebo's own, so a score earned with this node says nothing about
finding the cube with a camera. The camera policies in the same eval do not get
these poses.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

ROBOT, CUBE, BIN = "omnibot", "pick_place_cube", "pick_place_bin"
BASE_LINK_HEIGHT = 0.073


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def in_robot_frame(robot, thing):
    """(x, y, z, yaw) of ``thing`` in base_link. Both are (x, y, z, yaw) in the world."""
    dx, dy = thing[0] - robot[0], thing[1] - robot[1]
    c, s = math.cos(robot[3]), math.sin(robot[3])
    return (
        c * dx + s * dy,
        -s * dx + c * dy,
        thing[2] - robot[2] - BASE_LINK_HEIGHT,
        thing[3] - robot[3],
    )


class SimPickPoses(Node):
    def __init__(self):
        super().__init__("sim_pick_poses")
        if not self.get_parameter("use_sim_time").value:
            raise RuntimeError("sim_pick_poses runs only with use_sim_time")
        self._cube = self.create_publisher(PoseStamped, "/rl_arm/target_pose", 10)
        self._bin = self.create_publisher(PoseStamped, "/rl_arm/place_pose", 10)
        # Read from Gazebo itself. ros_gz_bridge drops the names of the poses.
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode

        self.declare_parameter("world", "apartment")
        topic = f"/world/{self.get_parameter('world').value}/pose/info"
        self._gazebo = GzNode()
        if not self._gazebo.subscribe(Pose_V, topic, self._on_poses):
            raise RuntimeError(f"could not subscribe to {topic} in Gazebo")

    def _on_poses(self, msg):
        found = {}
        for item in msg.pose:
            if item.name in (ROBOT, CUBE, BIN):
                p, q = item.position, item.orientation
                found[item.name] = (p.x, p.y, p.z, yaw_of(q))
        # Gazebo calls this from its own thread, also while ROS shuts down.
        if len(found) < 3 or not rclpy.ok():
            return
        for name, publisher in ((CUBE, self._cube), (BIN, self._bin)):
            x, y, z, yaw = in_robot_frame(found[ROBOT], found[name])
            out = PoseStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = "base_link"
            out.pose.position.x, out.pose.position.y, out.pose.position.z = x, y, z
            out.pose.orientation.z = math.sin(yaw / 2)
            out.pose.orientation.w = math.cos(yaw / 2)
            publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimPickPoses()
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
