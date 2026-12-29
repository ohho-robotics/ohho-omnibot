#!/usr/bin/env python3
"""Send the leader arm's pose to the follower through teleop_safety.

Off unless enabled:=true. leader_follow.py decides when commands are sent.

Subscribes:
  /arm/leader_states   leader pose (arm_driver_node with teleop_mode:=true)
  /arm/joint_states    follower pose
  /ohho/safety/state   teleop_safety armed state
  /control_mode, /emergency_stop, /arm/enable

Publishes:
  /arm/joint_commands/teleop_raw   checked by teleop_safety, then arm_cmd_mux
  /ohho/heartbeat                  only with publish_heartbeat:=true, and only
                                   while the leader arm is being read

The heartbeat also arms base driving in teleop_safety. Leave publish_heartbeat
false when a headset, phone or browser sends its own, so losing that client
still disarms the base. Not run on hardware.
"""

import time

from leader_follow import START_TOLERANCE_RAD
from leader_follow import LeaderFollow
from servo_offsets import JOINT_NAMES

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String

COMMAND_TOPIC = "/arm/joint_commands/teleop_raw"
HEARTBEAT_SEC = 0.1
TICK_SEC = 0.05
REPEAT_LOG_SEC = 5.0

# Matches the teleop_safety publisher, so a late start still learns the state.
SAFETY_STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class LeaderTeleopNode(Node):
    def __init__(self):
        super().__init__("leader_teleop_node")
        self.declare_parameter("enabled", False)
        self.declare_parameter("publish_heartbeat", False)
        self.declare_parameter("start_tolerance_rad", START_TOLERANCE_RAD)
        if not self.get_parameter("enabled").value:
            self.get_logger().info("Leader following is off (enabled:=false).")
            return

        self._follow = LeaderFollow(
            JOINT_NAMES,
            start_tolerance_rad=self.get_parameter("start_tolerance_rad").value,
        )
        self._was_following = False
        self._logged_at = 0.0
        self._command_pub = self.create_publisher(JointState, COMMAND_TOPIC, 10)
        self.create_subscription(
            JointState, "/arm/leader_states", self._leader_cb, 10
        )
        self.create_subscription(
            JointState, "/arm/joint_states", self._follower_cb, 10
        )
        self.create_subscription(
            String,
            "/ohho/safety/state",
            lambda msg: self._follow.on_safety_state(msg.data),
            SAFETY_STATE_QOS,
        )
        self.create_subscription(
            String,
            "/control_mode",
            lambda msg: self._follow.on_control_mode(msg.data),
            10,
        )
        self.create_subscription(
            Bool,
            "/emergency_stop",
            lambda msg: self._follow.on_emergency_stop(msg.data),
            10,
        )
        self.create_subscription(
            Bool,
            "/arm/enable",
            lambda msg: self._follow.on_arm_enable(msg.data),
            10,
        )
        # Wall time, like the teleop_safety watchdogs.
        clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(TICK_SEC, self._tick, clock=clock)
        if self.get_parameter("publish_heartbeat").value:
            self._heartbeat_pub = self.create_publisher(Empty, "/ohho/heartbeat", 10)
            self.create_timer(HEARTBEAT_SEC, self._heartbeat, clock=clock)
        self.get_logger().info(
            "Leader following is on. Hold both arms in the same pose to start."
        )

    def _leader_cb(self, msg):
        positions = self._follow.on_leader(
            list(msg.name), list(msg.position), time.monotonic()
        )
        if positions is None:
            return
        command = JointState()
        command.header.stamp = self.get_clock().now().to_msg()
        command.name = list(JOINT_NAMES)
        command.position = positions
        self._command_pub.publish(command)

    def _follower_cb(self, msg):
        self._follow.on_follower(
            list(msg.name), list(msg.position), time.monotonic()
        )

    def _heartbeat(self):
        if self._follow.leader_fresh(time.monotonic()):
            self._heartbeat_pub.publish(Empty())

    def _tick(self):
        now = time.monotonic()
        self._follow.tick(now)
        following = self._follow.following
        changed = following != self._was_following
        if changed or (not following and now - self._logged_at >= REPEAT_LOG_SEC):
            state = "" if following else "Not following: "
            self.get_logger().info(f"{state}{self._follow.reason}")
            self._logged_at = now
        self._was_following = following


def main(args=None):
    rclpy.init(args=args)
    node = LeaderTeleopNode()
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
