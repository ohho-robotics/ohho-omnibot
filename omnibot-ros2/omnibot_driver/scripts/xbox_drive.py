#!/usr/bin/env python3
"""Drives the base from an Xbox controller while the robot is in Xbox mode.

    /joy                  <- joy_node
    /control_mode/active  <- cmd_vel_mux
    /ohho/safety/state    <- teleop_safety
    /cmd_vel/xbox         -> cmd_vel_mux, which forwards it only in mode "xbox"

In every other mode this node publishes nothing, so a connected controller
cannot block the tablet or Nav2. Everything must be let go once after Xbox mode
is selected, and after the controller was silent, before it moves the robot.

``teleop_safety`` starts stopped until someone releases it. Driving by
controller is driving by hand, so it waits for that release too.
"""

import json
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy
from std_msgs.msg import String

try:
    from stop_latch import TOPIC_SAFETY_STATE  # installed next to this file
    from xbox_map import at_rest, command
except ImportError:
    from omnibot_driver.scripts.stop_latch import TOPIC_SAFETY_STATE
    from omnibot_driver.scripts.xbox_map import at_rest, command

XBOX_MODE = "xbox"
STOP = (0.0, 0.0, 0.0)
# joy_node repeats at 20 Hz while a controller is connected.
JOY_TIMEOUT_S = 0.3


class XboxDrive:
    """When the controller may drive. No ROS. Methods return what to publish."""

    def __init__(self):
        self.selected = False
        self._released = False
        self._armed = False
        self._joy_at = None

    def on_mode(self, mode):
        selected = mode.strip().lower() == XBOX_MODE
        if selected != self.selected:
            self.selected = selected
            self._armed = False

    def on_safety_state(self, raw):
        """`/ohho/safety/state`. Anything but a clear "not latched" is a stop."""
        try:
            self._released = json.loads(raw).get("latched") is False
        except (AttributeError, TypeError, ValueError):
            self._released = False
        if not self._released:
            self._armed = False

    def on_joy(self, axes, buttons, now):
        """The command for this reading, or None when nothing may be sent."""
        self._joy_at = now
        if not self.selected:
            return None
        if not self._armed:
            self._armed = self._released and at_rest(axes)
            return STOP
        return command(axes, buttons)

    def on_tick(self, now):
        """One stop when the controller has gone silent while driving."""
        if not self._armed or now - self._joy_at < JOY_TIMEOUT_S:
            return None
        self._armed = False
        return STOP


class XboxDriveNode(Node):
    def __init__(self):
        super().__init__("xbox_drive")
        self._drive = XboxDrive()
        self._pub = self.create_publisher(Twist, "/cmd_vel/xbox", 10)
        self.create_subscription(Joy, "/joy", self._on_joy, 10)
        self.create_subscription(String, "/control_mode/active", self._on_mode, 10)
        self.create_subscription(
            String,
            TOPIC_SAFETY_STATE,
            lambda msg: self._drive.on_safety_state(msg.data),
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self.create_timer(
            0.05, lambda: self._publish(self._drive.on_tick(time.monotonic()))
        )

    def _on_mode(self, msg):
        was = self._drive.selected
        self._drive.on_mode(msg.data)
        if self._drive.selected and not was:
            self.get_logger().info("Xbox mode. Let go of the controller once to start.")

    def _on_joy(self, msg):
        self._publish(self._drive.on_joy(msg.axes, msg.buttons, time.monotonic()))

    def _publish(self, twist):
        if twist is None:
            return
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = twist
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = XboxDriveNode()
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
