#!/usr/bin/env python3
"""
cmd_vel Multiplexer for OmniBot Hybrid Control.

Selects one cmd_vel source based on the active control mode and
forwards it to /cmd_vel/out, which the robot driver reads.

Topic routing
─────────────
  Inputs (one active at a time):
    /cmd_vel          ← Nav2 velocity_smoother (native Nav2 output)
    /cmd_vel/vla      ← VLA inference node
    /cmd_vel/teleop   ← teleop_safety (clients publish /cmd_vel/teleop_raw)
    /cmd_vel/rl       ← Isaac Lab RL navigation policy (rl_nav_node)
    /cmd_vel/xbox     ← xbox_drive, from the controller paired with the robot

  Mode control:
    /control_mode     ← std_msgs/String  "nav2" | "vla" | "teleop" | "rl_nav" |
                                         "xbox"
                                         sets base and arm together
    /base/control_mode ← std_msgs/String the same values, or "hold". Base only
    /arm/activity     ← std_msgs/String  JSON from arm_cmd_mux. When base and arm
                                         have separate modes, the base is locked
                                         while the arm works outside its carry
                                         pose, and slowed otherwise
    /ohho/control/state ← std_msgs/String while a person holds control, the two
                                         mode topics above are ignored
    /ohho/control/grant ← std_msgs/String mode changes from the person in control
    /emergency_stop   ← std_msgs/Bool    true holds every source and zeros output.
                                         false does not release it
    /ohho/safety/state ← std_msgs/String reports /ohho/estop_reset, which is the
                                         only release. The mode is teleop after it

  Staleness:
    source_timeout_s  default 0.3 s (may be lowered; longer values clamp to
                      0.3 s; 0 or negative keeps 0.3 s). When the active
                      source goes silent, one zero Twist is published on the
                      next staleness tick at or after the timeout.

  Output:
    /cmd_vel/out      → robot driver (remapped from /cmd_vel in hybrid launch)

  Feedback:
    /control_mode/active  → currently selected base mode (published at 1 Hz)
    /base/limit/active    → "free" | "slow" | "locked" (1 Hz and on change)

Usage
─────
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'vla'"
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'nav2'"
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'teleop'"
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'rl_nav'"
"""

import time

from omnibot_hybrid.control_grant import (
    TOPIC_CONTROL_GRANT,
    TOPIC_CONTROL_STATE,
    ControlLock,
    parse_grant,
)
from omnibot_hybrid.stream_gate import (
    DEFAULT_SOURCE_TIMEOUT_S,
    LIMIT_LOCKED,
    LIMIT_SLOW,
    VALID_MODES,
    StreamGate,
    normalize_mode,
)

from omnibot_hybrid.stop_latch import TOPIC_SAFETY_STATE

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

# How often the active source is checked for silence. The zero Twist is
# published on the first tick at or after source_timeout_s, so it is out
# by at most one tick after the timeout.
SOURCE_STALE_TICK_S = 0.05

# Matches the teleop_safety publisher, so a mux that starts late still learns
# about a stop that is already latched.
SAFETY_STATE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class CmdVelMux(Node):
    """
    Mode-based cmd_vel multiplexer.

    Parameters
    ----------
    default_mode : str
        Starting mode before any /control_mode message arrives.
        One of "teleop" (default), "nav2", "vla", "rl_nav", "xbox".
        An unknown value falls back to teleop.
    source_timeout_s : float
        Silence after which the active source is stale. Default 0.3 s.
        Lower positive values are kept. Values above 0.3 s clamp to 0.3 s.
        Zero, negative, and non-numeric values keep 0.3 s.
    """

    VALID_MODES = VALID_MODES
    SOURCE_STALE_TICK_S = SOURCE_STALE_TICK_S

    def __init__(self):
        super().__init__("cmd_vel_mux")

        self.declare_parameter("default_mode", "teleop")
        self.declare_parameter("source_timeout_s", DEFAULT_SOURCE_TIMEOUT_S)
        requested = self.get_parameter("default_mode").value
        raw_timeout = self.get_parameter("source_timeout_s").value
        self._gate = StreamGate(
            requested if isinstance(requested, str) else "",
            source_timeout_s=raw_timeout,
        )
        if self._gate.source_timeout_warning:
            self.get_logger().warn(self._gate.source_timeout_warning)
        if not isinstance(requested, str) or normalize_mode(requested) is None:
            self.get_logger().warn(
                f'Invalid default_mode "{requested}" — using "{self._gate.mode}".'
            )

        self._control = ControlLock()
        self._last_limit = None

        # ── Inputs ────────────────────────────────────────────────────────────
        self.create_subscription(Twist, "/cmd_vel", self._nav2_cb, 10)
        self.create_subscription(Twist, "/cmd_vel/vla", self._vla_cb, 10)
        self.create_subscription(Twist, "/cmd_vel/teleop", self._teleop_cb, 10)
        self.create_subscription(Twist, "/cmd_vel/rl", self._rl_nav_cb, 10)
        self.create_subscription(Twist, "/cmd_vel/xbox", self._xbox_cb, 10)
        self.create_subscription(String, "/control_mode", self._mode_cb, 10)
        self.create_subscription(
            String, "/base/control_mode", self._base_mode_cb, 10
        )
        self.create_subscription(String, "/arm/activity", self._arm_activity_cb, 10)
        self.create_subscription(
            String, TOPIC_CONTROL_STATE, self._control_state_cb, SAFETY_STATE_QOS
        )
        self.create_subscription(String, TOPIC_CONTROL_GRANT, self._grant_cb, 10)
        self.create_subscription(Bool, "/emergency_stop", self._estop_cb, 10)
        self.create_subscription(
            String, TOPIC_SAFETY_STATE, self._safety_state_cb, SAFETY_STATE_QOS
        )

        # ── Output ────────────────────────────────────────────────────────────
        self._out_pub = self.create_publisher(Twist, "/cmd_vel/out", 10)
        self._active_mode_pub = self.create_publisher(
            String, "/control_mode/active", 10
        )
        self._limit_pub = self.create_publisher(String, "/base/limit/active", 10)

        # Publish active mode at 1 Hz so other nodes can query it
        self.create_timer(1.0, self._publish_active_mode)
        self.create_timer(self.SOURCE_STALE_TICK_S, self._check_source_staleness)

        self.get_logger().info(
            f'CmdVelMux ready. Default mode: "{self._gate.mode}". '
            f"Source timeout: {self._gate.source_timeout_s:.3f}s. "
            f"Valid modes: {self.VALID_MODES}"
        )

    @property
    def _active_mode(self) -> str:
        return self._gate.mode

    @_active_mode.setter
    def _active_mode(self, value: str) -> None:
        self._gate.mode = value

    # ── Mode switch ───────────────────────────────────────────────────────────

    def _control_state_cb(self, msg: String) -> None:
        self._control.on_state(msg.data)

    def _open_mode_allowed(self, topic: str) -> bool:
        """Open mode topics are ignored while a person holds control."""
        if self._control.held:
            self.get_logger().warn(f"{topic} ignored: someone is in control.")
        return not self._control.held

    def _mode_cb(self, msg: String) -> None:
        if self._open_mode_allowed("/control_mode"):
            self._apply_mode(msg.data, self._gate.set_mode)

    def _base_mode_cb(self, msg: String) -> None:
        if self._open_mode_allowed("/base/control_mode"):
            self._apply_mode(msg.data, self._gate.set_base_mode)

    def _grant_cb(self, msg: String) -> None:
        grant = parse_grant(msg.data)
        if "both" in grant:
            self._apply_mode(grant["both"], self._gate.set_mode)
        if "base" in grant:
            self._apply_mode(grant["base"], self._gate.set_base_mode)

    def _arm_activity_cb(self, msg: String) -> None:
        self._gate.note_arm_report(msg.data, self._now())
        self._check_lock()

    def _apply_mode(self, raw, apply) -> None:
        previous = self._gate.mode
        if not apply(raw):
            shown = raw.strip().lower() if isinstance(raw, str) else raw
            if self._gate.emergency_stop and normalize_mode(raw):
                self.get_logger().warn(
                    f'Mode "{shown}" refused: emergency stop is latched. '
                    "Call /ohho/estop_reset, then select the mode again."
                )
                return
            self.get_logger().warn(
                f'Unknown mode "{shown}" ignored. Valid: {self.VALID_MODES}'
            )
            return
        if self._gate.take_base_stop():
            self._publish_zero_twist()
        if self._gate.mode != previous:
            self.get_logger().info(
                f"[CmdVelMux] Mode switch: {previous} → {self._gate.mode}"
            )
            self._publish_active_mode()
        self._check_lock()

    def _estop_cb(self, msg: Bool) -> None:
        was_stopped = self._gate.emergency_stop
        self._gate.set_emergency_stop(msg.data)
        self._after_stop_input(was_stopped)

    def _safety_state_cb(self, msg: String) -> None:
        was_stopped = self._gate.emergency_stop
        self._gate.note_safety_state(msg.data)
        self._after_stop_input(was_stopped)

    def _after_stop_input(self, was_stopped: bool) -> None:
        if self._gate.take_base_stop():
            self.get_logger().warn(
                "Emergency stop latched — zeroing /cmd_vel/out until "
                "/ohho/estop_reset."
            )
            self._publish_zero_twist()
            self._publish_active_mode()
        elif was_stopped and not self._gate.emergency_stop:
            self.get_logger().info(
                "Emergency stop reset. Mode is teleop until another is selected."
            )

    def _publish_zero_twist(self) -> None:
        self._out_pub.publish(Twist())

    def _now(self) -> float:
        """Monotonic seconds. A stalled ROS clock cannot freeze this watchdog."""
        return time.monotonic()

    def _check_source_staleness(self) -> None:
        """Publish one zero Twist when the active source has gone silent."""
        self._check_lock()
        if not self._gate.poll_staleness(self._now()):
            return
        self.get_logger().warn(
            f'Active source "{self._gate.mode}" silent for '
            f"{self._gate.source_timeout_s:.3f}s — zeroing /cmd_vel/out."
        )
        self._publish_zero_twist()

    def _forward(self, source: str, msg: Twist) -> None:
        if not self._gate.base_allows(source):
            return
        now = self._now()
        self._gate.note_forward(source, now)
        limit = self._gate.base_limit(now)
        if limit == LIMIT_LOCKED:
            self._publish_zero_twist()
            return
        if limit == LIMIT_SLOW:
            slowed = Twist()
            slowed.linear.x, slowed.linear.y, slowed.angular.z = self._gate.slow(
                msg.linear.x, msg.linear.y, msg.angular.z
            )
            msg = slowed
        self._out_pub.publish(msg)

    def _check_lock(self) -> None:
        """Zero the base on the call that locks it, and report the limit."""
        now = self._now()
        if self._gate.poll_lock(now):
            self._publish_zero_twist()
        limit = self._gate.base_limit(now)
        if limit != self._last_limit:
            self.get_logger().info(f"[CmdVelMux] Base limit: {limit}")
            self._last_limit = limit
            self._publish_limit()

    def _publish_limit(self) -> None:
        msg = String()
        msg.data = self._last_limit or "free"
        self._limit_pub.publish(msg)

    # ── Source callbacks ──────────────────────────────────────────────────────

    def _nav2_cb(self, msg: Twist) -> None:
        self._forward("nav2", msg)

    def _vla_cb(self, msg: Twist) -> None:
        self._forward("vla", msg)

    def _teleop_cb(self, msg: Twist) -> None:
        self._forward("teleop", msg)

    def _rl_nav_cb(self, msg: Twist) -> None:
        self._forward("rl_nav", msg)

    def _xbox_cb(self, msg: Twist) -> None:
        self._forward("xbox", msg)

    # ── Periodic feedback ─────────────────────────────────────────────────────

    def _publish_active_mode(self) -> None:
        msg = String()
        msg.data = self._active_mode
        self._active_mode_pub.publish(msg)
        self._publish_limit()


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
