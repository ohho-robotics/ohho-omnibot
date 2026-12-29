#!/usr/bin/env python3
"""
Arm Command Multiplexer for OmniBot.

Selects one arm joint command source and forwards it to /arm/joint_commands/out.
arm_driver_node subscribes to /arm/joint_commands/out.

Topic routing
─────────────
  Inputs (one active at a time):
    /arm/joint_commands/teleop  ← teleop_safety (clients publish .../teleop_raw)
    /arm/joint_commands/policy  ← policy_node
    /arm/joint_commands         ← deprecated alias of the policy input (one release)
    /arm/joint_commands/rl      ← RL arm policy (rl_arm_node)

  Mode control:
    /control_mode  ← std_msgs/String  "teleop" | "vla" | "nav2" | "rl_nav"
    /arm/cmd_mode  ← std_msgs/String  "policy" | "rl_arm"
    /emergency_stop ← std_msgs/Bool   true holds every arm source.
                                      false does not release it
    /ohho/safety/state ← std_msgs/String  reports /ohho/estop_reset, the only
                                      release. Control mode is teleop after it

  Output:
    /arm/joint_commands/out  → arm_driver_node

  Feedback:
    /arm/cmd_mode/active  → policy or rl_arm preference (published at 1 Hz).
                            In teleop the forwarded source is the teleop topic
                            regardless of this preference.

Usage
─────
  # VR / Android arm commands forward. Policy and RL stay held.
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'teleop'"

  # Autonomous arm motion stays idle until a human sets /control_mode.
  ros2 topic pub /control_mode std_msgs/msg/String "data: 'vla'"
  ros2 topic pub /arm/cmd_mode std_msgs/msg/String "data: 'policy'"

  ros2 topic pub /control_mode std_msgs/msg/String "data: 'rl_nav'"
  ros2 topic pub /arm/cmd_mode std_msgs/msg/String "data: 'rl_arm'"

Startup control mode is teleop. /arm/joint_commands/teleop is forwarded
while e-stop is clear. Policy and RL arm commands are not forwarded until
/control_mode is vla, nav2, or rl_nav. /arm/joint_commands is a deprecated
alias of /arm/joint_commands/policy for one release (same hold). Base
teleop uses /cmd_vel/teleop and is not gated here. Not run on hardware
in this change.

teleop_recorder_node records /arm/leader_states. It does not publish arm
joint commands.

This mux does not clamp, hold, or drop torque. arm_driver_node applies
those checks on /arm/joint_commands/out (emergency stop, 200 ms silence
hold, joint limits, and MAX_JOINT_DELTA_RAD per cycle).
"""

from omnibot_rl.arm_stream_gate import (
    TOPIC_JOINT_COMMANDS_OUT,
    TOPIC_JOINT_COMMANDS_POLICY,
    TOPIC_JOINT_COMMANDS_POLICY_ALIAS,
    TOPIC_JOINT_COMMANDS_RL,
    TOPIC_JOINT_COMMANDS_TELEOP,
    ArmStreamGate,
    normalize_control_mode,
)
from omnibot_rl.stop_latch import TOPIC_SAFETY_STATE

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

# Matches the teleop_safety publisher, so a mux that starts late still learns
# about a stop that is already latched.
SAFETY_STATE_QOS = QoSProfile(
    depth=10,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class ArmCmdMux(Node):
    """
    Mode-based arm joint command multiplexer.

    Parameters
    ----------
    default_mode : str
        Arm source preferred once /control_mode is autonomous.
        "policy", "rl_arm", or "teleop" (default). Any value still starts
        with control mode teleop, so arm outputs stay idle at startup.
    """

    VALID_MODES = ("policy", "rl_arm")

    def __init__(self):
        super().__init__("arm_cmd_mux")

        self.declare_parameter("default_mode", "teleop")
        requested = self.get_parameter("default_mode").value
        self._gate = ArmStreamGate.from_default_mode(requested)
        self._active_mode: str = self._gate.arm_mode
        self._alias_warned = False

        # ── Inputs ────────────────────────────────────────────────────────────
        self.create_subscription(
            JointState, TOPIC_JOINT_COMMANDS_TELEOP, self._teleop_cb, 10
        )
        self.create_subscription(
            JointState, TOPIC_JOINT_COMMANDS_POLICY, self._policy_cb, 10
        )
        # Deprecated alias of the policy input. Remove after one release.
        self.create_subscription(
            JointState, TOPIC_JOINT_COMMANDS_POLICY_ALIAS, self._policy_alias_cb, 10
        )
        self.create_subscription(
            JointState, TOPIC_JOINT_COMMANDS_RL, self._rl_arm_cb, 10
        )
        self.create_subscription(String, "/arm/cmd_mode", self._mode_cb, 10)
        self.create_subscription(String, "/control_mode", self._control_mode_cb, 10)
        self.create_subscription(Bool, "/emergency_stop", self._estop_cb, 10)
        self.create_subscription(
            String, TOPIC_SAFETY_STATE, self._safety_state_cb, SAFETY_STATE_QOS
        )

        # ── Output ────────────────────────────────────────────────────────────
        self._out_pub = self.create_publisher(
            JointState, TOPIC_JOINT_COMMANDS_OUT, 10
        )
        self._active_mode_pub = self.create_publisher(
            String, "/arm/cmd_mode/active", 10
        )

        self.create_timer(1.0, self._publish_active_mode)

        self.get_logger().info(
            f'ArmCmdMux ready. Control mode: "{self._gate.control_mode}" '
            f"(teleop arm forwarded; policy and RL held). "
            f'Arm source preference: "{self._active_mode}". '
            f"Valid arm sources: {self.VALID_MODES}"
        )

    # ── Mode switch ───────────────────────────────────────────────────────────

    def _mode_cb(self, msg: String) -> None:
        if not self._gate.set_arm_mode(msg.data):
            shown = msg.data.strip().lower() if isinstance(msg.data, str) else msg.data
            self.get_logger().warn(
                f'Unknown arm mode "{shown}" ignored. Valid: {self.VALID_MODES}'
            )
            return
        if self._gate.arm_mode != self._active_mode:
            self.get_logger().info(
                f"[ArmCmdMux] Mode: {self._active_mode} → {self._gate.arm_mode}"
            )
            self._active_mode = self._gate.arm_mode
            self._publish_active_mode()

    def _control_mode_cb(self, msg: String) -> None:
        previous = self._gate.control_mode
        if not self._gate.set_control_mode(msg.data):
            shown = msg.data.strip().lower() if isinstance(msg.data, str) else msg.data
            if self._gate.emergency_stop and normalize_control_mode(msg.data):
                self.get_logger().warn(
                    f'Control mode "{shown}" refused: emergency stop is latched. '
                    "Call /ohho/estop_reset, then select the mode again."
                )
                return
            self.get_logger().warn(
                f'Unknown control mode "{shown}" ignored. '
                f"Valid: {ArmStreamGate.VALID_CONTROL_MODES}"
            )
            return
        if self._gate.arm_mode != self._active_mode:
            self._active_mode = self._gate.arm_mode
            self._publish_active_mode()
        if self._gate.control_mode != previous:
            self.get_logger().info(
                f"[ArmCmdMux] Control mode: {previous} → {self._gate.control_mode}"
            )

    def _estop_cb(self, msg: Bool) -> None:
        was_stopped = self._gate.emergency_stop
        self._gate.set_emergency_stop(msg.data)
        self._log_stop_change(was_stopped)

    def _safety_state_cb(self, msg: String) -> None:
        was_stopped = self._gate.emergency_stop
        self._gate.note_safety_state(msg.data)
        self._log_stop_change(was_stopped)

    def _log_stop_change(self, was_stopped: bool) -> None:
        stopped = self._gate.emergency_stop
        if stopped and not was_stopped:
            self.get_logger().warn(
                "Emergency stop latched — arm commands held until /ohho/estop_reset."
            )
        elif was_stopped and not stopped:
            self.get_logger().info(
                "Emergency stop reset. Control mode is teleop until another "
                "is selected."
            )

    # ── Source callbacks ──────────────────────────────────────────────────────

    def _teleop_cb(self, msg: JointState) -> None:
        if self._gate.allows("teleop"):
            self._out_pub.publish(msg)

    def _policy_cb(self, msg: JointState) -> None:
        if self._gate.allows("policy"):
            self._out_pub.publish(msg)

    def _policy_alias_cb(self, msg: JointState) -> None:
        if not self._alias_warned:
            self._alias_warned = True
            self.get_logger().warn(
                "/arm/joint_commands is deprecated. Publish "
                "/arm/joint_commands/policy. The alias is held and forwarded "
                "with the policy source and will be removed after one release."
            )
        self._policy_cb(msg)

    def _rl_arm_cb(self, msg: JointState) -> None:
        if self._gate.allows("rl_arm"):
            self._out_pub.publish(msg)

    # ── Periodic feedback ─────────────────────────────────────────────────────

    def _publish_active_mode(self) -> None:
        msg = String()
        msg.data = self._active_mode
        self._active_mode_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ArmCmdMux()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
