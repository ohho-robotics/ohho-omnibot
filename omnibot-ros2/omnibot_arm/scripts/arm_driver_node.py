#!/usr/bin/env python3
"""
SO-101 arm driver node for OmniBot mobile manipulation.

Interfaces with the SO-ARM100/SO-101 6-DOF arm via FeetechMotorsBus (LeRobot
0.3.3, wrapped by feetech_bus.py). A missing library or a failed connection
stops the node with an error. Simulation runs only with simulate:=true.

Topics published:
  /arm/joint_states  (sensor_msgs/JointState)  - follower arm positions
  /arm/leader_states (sensor_msgs/JointState)  - leader arm positions (teleop_mode only)

Topics subscribed:
  /arm/joint_commands/out (sensor_msgs/JointState) - commanded positions for follower
                          routed via arm_cmd_mux (omnibot_rl), which selects
                          teleop (/arm/joint_commands/teleop), policy
                          (/arm/joint_commands/policy), or RL (/arm/joint_commands/rl)
  /arm/enable             (std_msgs/Bool)           - enable/disable torque
  /emergency_stop         (std_msgs/Bool)           - true forces Torque_Enable 0

Safety (limits, per-cycle delta, command-timeout hold, e-stop torque latch)
lives in arm_safety.py so it can be tested without ROS. This node only
reads parameters, calls that helper, and writes the bus. Position servos
only — no force control. Home ticks are chosen by servo_offsets.py before
the bus is opened. Untested on hardware.
"""

import collections
import math
import statistics as _statistics
import sys
import time

from arm_math import clamp_radians as _clamp_radians
from arm_math import radians_to_ticks as _radians_to_ticks
from arm_math import ticks_to_radians as _ticks_to_radians
from arm_safety import COMMAND_TIMEOUT_SEC
from arm_safety import MAX_JOINT_DELTA_RAD
from arm_safety import ArmSafety
from arm_safety import complete_command
from arm_safety import open_hardware_bus
from feetech_bus import ArmBusError
from feetech_bus import FeetechArmBus
from servo_offsets import FACTORY_HOME_TICKS
from servo_offsets import home_ticks_for_node
from servo_offsets import package_config_dir

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool

# ---------------------------------------------------------------------------
# Optional LeRobot import
# ---------------------------------------------------------------------------
try:
    import lerobot.motors.feetech  # noqa: F401 — feetech_bus.py uses it

    LEROBOT_AVAILABLE = True
    LEROBOT_IMPORT_ERROR = ""
except ImportError as exc:
    LEROBOT_AVAILABLE = False
    LEROBOT_IMPORT_ERROR = str(exc)


class ArmDriverNode(Node):
    """ROS 2 driver for the SO-101 arm using FeetechMotorsBus."""

    def __init__(self):
        super().__init__("arm_driver_node")

        # ------------------------------------------------------------------
        # Parameters
        # ------------------------------------------------------------------
        self.declare_parameter("follower_port", "/dev/ttyACM0")
        self.declare_parameter("leader_port", "/dev/ttyACM1")
        self.declare_parameter("baudrate", 1000000)
        self.declare_parameter("publish_rate", 100.0)
        self.declare_parameter("teleop_mode", False)
        self.declare_parameter("ticks_per_rev", 4096)
        self.declare_parameter(
            "joint_names",
            [
                "arm_shoulder_pan",
                "arm_shoulder_lift",
                "arm_elbow_flex",
                "arm_wrist_flex",
                "arm_wrist_roll",
                "arm_gripper",
            ],
        )
        self.declare_parameter("motor_ids", [1, 2, 3, 4, 5, 6])
        self.declare_parameter("home_ticks", list(FACTORY_HOME_TICKS))
        self.declare_parameter("calibration_file", "")
        self.declare_parameter("robot_id", "")
        # arm.launch.py sets this after it has already chosen home_ticks.
        self.declare_parameter("home_ticks_resolved", False)
        self.declare_parameter("joint_min", [-3.14, -1.57, -1.57, -1.57, -3.14, -0.1])
        self.declare_parameter("joint_max", [3.14, 1.57, 1.57, 1.57, 3.14, 0.8])
        # Same limit OHH-100 reuses (arm_safety.MAX_JOINT_DELTA_RAD).
        self.declare_parameter("max_joint_delta_rad", MAX_JOINT_DELTA_RAD)
        # Hold the last /arm/joint_commands/out target after this silence.
        self.declare_parameter("command_timeout_sec", COMMAND_TIMEOUT_SEC)
        # Set True to publish rolling cycle-time stats to /diagnostics at 1 Hz.
        self.declare_parameter("publish_diagnostics", False)
        # Simulation launches set this so the Feetech bus is never opened.
        # Default False means the real arm, or an error. Never a fallback.
        self.declare_parameter("simulate", False)

        self.follower_port = self.get_parameter("follower_port").value
        self.leader_port = self.get_parameter("leader_port").value
        self.baudrate = self.get_parameter("baudrate").value
        self.publish_rate = self.get_parameter("publish_rate").value
        self.teleop_mode = self.get_parameter("teleop_mode").value
        self.ticks_per_rev = self.get_parameter("ticks_per_rev").value
        self.joint_names = list(self.get_parameter("joint_names").value)
        self.motor_ids = list(self.get_parameter("motor_ids").value)
        resolution = home_ticks_for_node(
            home_ticks_param=self.get_parameter("home_ticks").value,
            calibration_file=self.get_parameter("calibration_file").value,
            robot_id=self.get_parameter("robot_id").value,
            resolved_by_launch=self.get_parameter("home_ticks_resolved").value,
            config_dir=package_config_dir(),
        )
        self.home_ticks = list(resolution.home_ticks)
        self.home_ticks_source = resolution.source
        self._home_ticks_warning = resolution.warning
        self._home_ticks_detail = resolution.detail
        self.set_parameters(
            [
                Parameter(
                    "home_ticks",
                    Parameter.Type.INTEGER_ARRAY,
                    list(self.home_ticks),
                )
            ]
        )
        self.joint_min = list(self.get_parameter("joint_min").value)
        self.joint_max = list(self.get_parameter("joint_max").value)
        self.max_joint_delta_rad = float(
            self.get_parameter("max_joint_delta_rad").value
        )
        self.command_timeout_sec = float(
            self.get_parameter("command_timeout_sec").value
        )
        self.simulate = bool(self.get_parameter("simulate").value)

        self.num_joints = len(self.joint_names)
        self.ticks_per_rad = self.ticks_per_rev / (2.0 * math.pi)
        self._diag_enabled = self.get_parameter("publish_diagnostics").value

        # Rolling timing accumulators (active only when _diag_enabled=True)
        self._t_read_follower = collections.deque(maxlen=100)
        self._t_publish = collections.deque(maxlen=100)
        self._t_read_leader = collections.deque(maxlen=100)

        # ------------------------------------------------------------------
        # State
        # ------------------------------------------------------------------
        self.follower_bus = None
        self.leader_bus = None
        self.sim_positions = [0.0] * self.num_joints  # simulation passthrough
        self._safety = ArmSafety(
            joint_min=self.joint_min,
            joint_max=self.joint_max,
            max_joint_delta_rad=self.max_joint_delta_rad,
            command_timeout_sec=self.command_timeout_sec,
        )
        self.torque_enabled = self._safety.torque_enabled

        # ------------------------------------------------------------------
        # Publishers
        # ------------------------------------------------------------------
        self.joint_state_pub = self.create_publisher(
            JointState, "/arm/joint_states", 10
        )
        if self.teleop_mode:
            self.leader_state_pub = self.create_publisher(
                JointState, "/arm/leader_states", 10
            )

        # ------------------------------------------------------------------
        # Subscribers
        # ------------------------------------------------------------------
        self.create_subscription(
            JointState, "/arm/joint_commands/out", self.joint_command_cb, 10
        )
        self.create_subscription(Bool, "/arm/enable", self.enable_cb, 10)
        self.create_subscription(
            Bool, "/emergency_stop", self.emergency_stop_cb, 10
        )

        # Log calibration before any bus open. Factory 2048s are not this robot.
        if self._home_ticks_warning:
            self.get_logger().warn(self._home_ticks_warning)
        elif self._home_ticks_detail:
            self.get_logger().info(self._home_ticks_detail)

        # ------------------------------------------------------------------
        # Connect hardware
        # ------------------------------------------------------------------
        if open_hardware_bus(self.simulate, LEROBOT_AVAILABLE):
            self.connect_follower()
            if self.teleop_mode:
                self.connect_leader()
        elif self.simulate:
            self.get_logger().info(
                "simulate:=true — Feetech bus stays closed. "
                "Joint states mirror commanded positions. "
                "Joint clamps, command timeout, and e-stop still apply."
            )
        else:
            self._fail(
                f"LeRobot's Feetech bus cannot be imported ({LEROBOT_IMPORT_ERROR}). "
                "Run scripts/setup_pi.sh --arm, then source scripts/robot_env.sh. "
                "To run without an arm, set simulate:=true."
            )

        # ------------------------------------------------------------------
        # Timer
        # ------------------------------------------------------------------
        timer_period = 1.0 / self.publish_rate
        self.create_timer(timer_period, self.publish_states)

        if self._diag_enabled:
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

            self._DiagnosticArray = DiagnosticArray
            self._DiagnosticStatus = DiagnosticStatus
            self._KeyValue = KeyValue
            self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
            self.create_timer(1.0, self._publish_diagnostics)

        self.get_logger().info(
            f"ArmDriverNode started | hardware={'real' if self.follower_bus else 'sim'} "
            f"| teleop={self.teleop_mode} | joints={self.joint_names} "
            f"| home_ticks={self.home_ticks} source={self.home_ticks_source} "
            f"| max_joint_delta_rad={self.max_joint_delta_rad} "
            f"| command_timeout_sec={self.command_timeout_sec}"
        )

    # ------------------------------------------------------------------
    # Hardware connection helpers
    # ------------------------------------------------------------------

    def _fail(self, message):
        """Log why the real arm cannot be used, then stop the node."""
        self.get_logger().error(message)
        raise ArmBusError(message)

    def _open_bus(self, role, port):
        try:
            bus = FeetechArmBus(
                port, self.joint_names, self.motor_ids, baudrate=self.baudrate
            )
            bus.connect()
            if role == "leader":
                # The leader is moved by hand, so it must be limp.
                bus.write("Torque_Enable", {name: 0 for name in self.joint_names})
        except Exception as exc:
            self._close_buses()
            self._fail(
                f"Failed to connect the {role} arm on {port}: {exc}. "
                "To run without an arm, set simulate:=true."
            )
        self.get_logger().info(f"{role.capitalize()} bus connected on {port}")
        return bus

    def connect_follower(self):
        """Connect to the follower arm bus."""
        self.follower_bus = self._open_bus("follower", self.follower_port)

    def connect_leader(self):
        """Connect to the leader arm bus (teleop mode only)."""
        self.leader_bus = self._open_bus("leader", self.leader_port)

    def _close_buses(self):
        """Close open ports. Does not change torque."""
        for role in ("follower", "leader"):
            bus = getattr(self, f"{role}_bus")
            if bus is None:
                continue
            try:
                bus.disconnect()
                self.get_logger().info(f"{role.capitalize()} bus disconnected.")
            except Exception as exc:
                self.get_logger().warn(f"Error disconnecting {role}: {exc}")
            setattr(self, f"{role}_bus", None)

    # ------------------------------------------------------------------
    # Unit conversions
    # ------------------------------------------------------------------

    def ticks_to_radians(self, ticks_list):
        """Convert raw servo ticks to joint angles in radians."""
        return _ticks_to_radians(ticks_list, self.home_ticks, self.ticks_per_rad)

    def radians_to_ticks(self, radians_list):
        """Convert joint angles in radians to servo ticks."""
        return _radians_to_ticks(radians_list, self.home_ticks, self.ticks_per_rad)

    def clamp_radians(self, radians_list):
        """Clamp joint angles to declared limits."""
        return _clamp_radians(radians_list, self.joint_min, self.joint_max)

    # ------------------------------------------------------------------
    # Publish timer
    # ------------------------------------------------------------------

    def publish_states(self):
        now = self.get_clock().now().to_msg()

        # --- follower arm ---
        _t0 = time.perf_counter() if self._diag_enabled else None
        positions = self._read_follower_positions()
        _t1 = time.perf_counter() if self._diag_enabled else None

        # None is a failed read. Publish nothing, so consumers see it go stale.
        if positions is not None:
            js = JointState()
            js.header.stamp = now
            js.name = self.joint_names
            js.position = positions
            self.joint_state_pub.publish(js)

        _t2 = time.perf_counter() if self._diag_enabled else None

        if self._diag_enabled and _t0 is not None:
            self._t_read_follower.append((_t1 - _t0) * 1000.0)
            self._t_publish.append((_t2 - _t1) * 1000.0)

        # --- leader arm (teleop only) ---
        if self.teleop_mode and hasattr(self, "leader_state_pub"):
            _tl0 = time.perf_counter() if self._diag_enabled else None
            leader_pos = self._read_leader_positions()
            if self._diag_enabled and _tl0 is not None:
                self._t_read_leader.append((time.perf_counter() - _tl0) * 1000.0)

            if leader_pos is not None:
                ljs = JointState()
                ljs.header.stamp = now
                ljs.name = self.joint_names
                ljs.position = leader_pos
                self.leader_state_pub.publish(ljs)

        self._hold_stale_command()

    def _hold_stale_command(self):
        """Re-send the last target once when /arm/joint_commands/out goes quiet."""
        action = self._safety.hold_if_stale(time.monotonic())
        if action.message:
            self.get_logger().warn(action.message)
        if action.rewrite:
            self._write_joint_targets(action.positions)

    def _read_follower_positions(self):
        """Follower positions in radians. None when the bus read fails."""
        if self.follower_bus is not None:
            try:
                ticks_dict = self.follower_bus.read("Present_Position")
                ticks = [ticks_dict[name] for name in self.joint_names]
                return self.ticks_to_radians(ticks)
            except Exception as exc:
                self.get_logger().warn(
                    f"Follower read error: {exc}", throttle_duration_sec=5.0
                )
                return None
        return list(self.sim_positions)

    def _read_leader_positions(self):
        """Leader positions in radians. None without a leader or a good read."""
        if self.leader_bus is not None:
            try:
                ticks_dict = self.leader_bus.read("Present_Position")
                ticks = [ticks_dict[name] for name in self.joint_names]
                return self.ticks_to_radians(ticks)
            except Exception as exc:
                self.get_logger().warn(
                    f"Leader read error: {exc}", throttle_duration_sec=5.0
                )
        return None

    # ------------------------------------------------------------------
    # Subscribers
    # ------------------------------------------------------------------

    def _publish_diagnostics(self) -> None:
        msg = self._DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        def _make(name, deque_, warn_ms, err_ms):
            st = self._DiagnosticStatus()
            st.name = name
            if not deque_:
                st.level = self._DiagnosticStatus.OK
                st.message = "no data"
                return st
            s = sorted(deque_)
            n = len(s)
            p95 = s[max(0, int(0.95 * n) - 1)]
            st.level = (
                self._DiagnosticStatus.ERROR
                if p95 > err_ms
                else self._DiagnosticStatus.WARN
                if p95 > warn_ms
                else self._DiagnosticStatus.OK
            )
            st.message = f"p95={p95:.2f}ms"
            for k, v in [
                ("mean_ms", _statistics.mean(s)),
                ("p50_ms", s[n // 2]),
                ("p95_ms", p95),
                ("max_ms", s[-1]),
            ]:
                kv = self._KeyValue()
                kv.key = k
                kv.value = f"{v:.3f}"
                st.values.append(kv)
            return st

        msg.status = [
            _make("arm_driver/follower_read_ms", self._t_read_follower, 5.0, 20.0),
            _make("arm_driver/publish_ms", self._t_publish, 1.0, 5.0),
            _make("arm_driver/leader_read_ms", self._t_read_leader, 5.0, 20.0),
        ]
        self._diag_pub.publish(msg)

    def joint_command_cb(self, msg: JointState):
        """Receive commanded joint positions and write to follower arm."""
        reference = self._safety.last_command
        if reference is None:
            reference = self._read_follower_positions()
        if reference is None:
            self.get_logger().warn(
                "Ignoring joint command: the present position cannot be read.",
                throttle_duration_sec=5.0,
            )
            return
        commanded, error = complete_command(
            msg.name, msg.position, self.joint_names, reference
        )
        if error:
            self.get_logger().warn(
                f"Ignoring joint command: {error}.", throttle_duration_sec=5.0
            )
            return
        action = self._safety.accept_command(
            commanded, time.monotonic(), reference
        )
        if not action.write:
            return
        self._write_joint_targets(action.positions)

    def _write_joint_targets(self, positions):
        """Write a position goal. Simulation mirrors it in sim_positions."""
        if self.follower_bus is not None:
            try:
                ticks = self.radians_to_ticks(positions)
                values_dict = {
                    name: tick for name, tick in zip(self.joint_names, ticks)
                }
                self.follower_bus.write("Goal_Position", values_dict)
            except Exception as exc:
                self.get_logger().warn(
                    f"Follower write error: {exc}", throttle_duration_sec=5.0
                )
        else:
            self.sim_positions = list(positions)

    def _log_action(self, action):
        if not action.message:
            return
        if action.level == "warn":
            self.get_logger().warn(action.message)
        else:
            self.get_logger().info(action.message)

    def _write_torque_enable(self, value):
        """Write Torque_Enable. value 0 disables, 1 enables, None skips the bus."""
        self.torque_enabled = self._safety.torque_enabled
        if self.follower_bus is None or value is None:
            return
        try:
            values_dict = {name: int(value) for name in self.joint_names}
            self.follower_bus.write("Torque_Enable", values_dict)
        except Exception as exc:
            self.get_logger().warn(f"Torque write error: {exc}")

    def _read_present_positions_on_enable(self):
        """Read measured joint positions from bus on torque-on.

        Returns list of radians on success, or None if bus is connected but read fails.
        In simulation (follower_bus is None), returns sim_positions.
        """
        if self.follower_bus is not None:
            try:
                ticks_dict = self.follower_bus.read("Present_Position")
                ticks = [int(ticks_dict[name]) for name in self.joint_names]
                rads = self.ticks_to_radians(ticks)
                return [float(r) for r in rads]
            except Exception as exc:
                self.get_logger().warn(
                    f"Follower read error on torque-on: {exc}"
                )
                return None
        return list(self.sim_positions)

    def enable_cb(self, msg: Bool):
        """Enable or disable torque. Ignored while /emergency_stop is true."""
        action = self._safety.on_arm_enable(bool(msg.data))
        self._log_action(action)
        self._write_torque_enable(action.value)
        if action.value == 1:
            measured = self._read_present_positions_on_enable()
            if measured is not None:
                self._safety.seed_target(measured, time.monotonic())
                self._write_joint_targets(measured)
            else:
                self.get_logger().warn(
                    "Cannot read present position on torque-on; initial goal not written."
                )

    def emergency_stop_cb(self, msg: Bool):
        """Drop follower torque. Clearing the stop does not turn it back on."""
        action = self._safety.on_emergency_stop(bool(msg.data))
        self._log_action(action)
        self._write_torque_enable(action.value)

    # ------------------------------------------------------------------
    # Cleanup
    # ------------------------------------------------------------------

    def destroy_node(self):
        """Disable torque then disconnect buses before shutdown."""
        if self.follower_bus is not None:
            try:
                torque_off = {name: 0 for name in self.joint_names}
                self.follower_bus.write("Torque_Enable", torque_off)
                self.get_logger().info("Arm torque disabled before shutdown.")
            except Exception as exc:
                self.get_logger().warn(f"Error disabling torque: {exc}")
        self._close_buses()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    try:
        node = ArmDriverNode()
    except ArmBusError:
        # Already logged. A non-zero exit makes ros2 launch report it.
        rclpy.shutdown()
        sys.exit(1)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
