#!/usr/bin/env python3
"""Simulation only: report where Gazebo says an object is.

On the robot ``rl_object_pose_node`` sees a marker with the wrist camera. This
node takes the exact pose from the simulator instead and publishes it on the
same topic, ``/rl_arm/target_pose`` in ``base_link``. It says nothing about how
well the camera would do.
"""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


SAME_MOMENT_S = 0.05


def _seconds(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class SimObjectPose(Node):
    def __init__(self):
        super().__init__("sim_object_pose")
        if not self.get_parameter("use_sim_time").value:
            raise RuntimeError("sim_object_pose runs only with use_sim_time")
        self._robot = deque(maxlen=200)  # (time, pose), newest last
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        self._pub = self.create_publisher(PoseStamped, "/rl_arm/target_pose", 10)
        # In the planar simulator /odom is the exact pose in the world.
        self.create_subscription(Odometry, "/odom", self._on_robot, 10)
        self.create_subscription(Odometry, "/ohho/sim/object", self._on_object, 10)

    def _on_robot(self, msg):
        self._robot.append((_seconds(msg), msg.pose.pose))

    def _on_object(self, msg):
        # Both poses must be from the same moment. A late robot pose would look
        # like the object moving away while the robot drives.
        at, thing = _seconds(msg), msg.pose.pose
        if not self._robot:
            return
        robot_at, robot = min(self._robot, key=lambda item: abs(item[0] - at))
        if abs(robot_at - at) > SAME_MOMENT_S:
            return
        try:
            mount = self._tf.lookup_transform(
                "base_footprint", "base_link", rclpy.time.Time()
            ).transform.translation
        except TransformException:
            return
        q = robot.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        dx = thing.position.x - robot.position.x
        dy = thing.position.y - robot.position.y
        out = PoseStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "base_link"
        out.pose.position.x = math.cos(yaw) * dx + math.sin(yaw) * dy - mount.x
        out.pose.position.y = -math.sin(yaw) * dx + math.cos(yaw) * dy - mount.y
        out.pose.position.z = thing.position.z - robot.position.z - mount.z
        out.pose.orientation.w = 1.0
        self._pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimObjectPose()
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
