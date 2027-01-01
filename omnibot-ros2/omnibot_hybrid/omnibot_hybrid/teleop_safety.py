#!/usr/bin/env python3
"""Robot-side SafetyGate between human teleop and the muxes.

Clients (Quest and Android) publish:

    /cmd_vel/teleop_raw
    /arm/joint_commands/teleop_raw
    /ohho/heartbeat          std_msgs/Empty, 10 Hz
    /emergency_stop          std_msgs/Bool

A client that wants to be the only one in control uses these instead:

    /ohho/control/request    std_msgs/String JSON
                             {"action": "claim" | "take" | "release",
                              "client": id, "name": shown to others}
    /ohho/control/command    std_msgs/String JSON, at least 5 Hz while driving
                             {"client", "ticket", "seq"} and any of
                             "twist" [vx, vy, wz], "joints" {name: rad},
                             "mode", "base", "arm", "mission"

While someone holds control, the four topics above are ignored except
/emergency_stop, which works for everyone at all times. See control_desk.

This node publishes:

    /ohho/control/state      std_msgs/String JSON: who is in control
    /ohho/control/grant      std_msgs/String JSON: mode changes for the muxes
    /cmd_vel/teleop
    /arm/joint_commands/teleop
    /ohho/safety/state       std_msgs/String JSON
                             {"armed", "latched", "reason"}

``/ohho/estop_reset`` (std_srvs/Trigger) is the only way to clear a latched
e-stop. The gate starts latched, so a restart stays stopped until that
service succeeds. Publishing ``/emergency_stop`` false does not clear it.
The service refuses while the stop is still asserted.

Caps are the OmniBot ceilings in ``teleop_gate`` (0.2 m/s, 1.0 rad/s). This
node declares no speed, acceleration, or timeout parameter, so a client
cannot raise them. The watchdogs use wall time (``use_sim_time`` true is
rejected). The 300 ms run from when a message was sent, not from when its
callback ran, so commands left in a queue by a dead client do not restart them
(QueueDelay in ``teleop_gate`` keeps a client's clock error out of this). A
thread wakes at that deadline, and at least every 5 ms, even when subscription
callbacks fill the executor. The zero is published before the trip is logged
or written to the audit file.
"""

from __future__ import annotations

import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger

from omnibot_hybrid.control_desk import (
    TOPIC_CONTROL_COMMAND,
    TOPIC_CONTROL_REQUEST,
    ControlDesk,
)
from omnibot_hybrid.control_grant import (
    TOPIC_CONTROL_GRANT,
    TOPIC_CONTROL_STATE,
    grant_json,
)
from omnibot_hybrid.teleop_gate import (
    CMD_TIMEOUT_S,
    HARD_MAX_VX,
    HARD_MAX_WZ,
    QueueDelay,
    TeleopGate,
    parameter_change_allowed,
)

# 300 ms timeout plus one tick stays inside the 350 ms stop budget. The
# thread sleeps to the exact deadline when that is sooner than its tick.
# The executor timer is the backup. The thread below is what wakes on time
# when joint-state callbacks are queued in front of it.
TICK_PERIOD_S = 0.01
WATCHDOG_TICK_S = 0.005

_STATE_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class TeleopSafety(Node):
    """Apply TeleopGate and publish the mux inputs."""

    def __init__(self, clock=None, audit_dir=None):
        super().__init__("teleop_safety")
        self._own_clock = clock is None
        self._clock = clock or time.monotonic
        self._gate = TeleopGate(clock=self._clock, audit_dir=audit_dir)
        self._desk = ControlDesk(first_ticket=time.time())
        self._last_control = ""
        self._last_control_pub = 0.0
        self._refusal = None
        self._apply_lock = threading.Lock()
        self._last_state = ""
        self._last_state_pub = 0.0
        self._watchdog = None
        self._watchdog_stop = None

        self.add_on_set_parameters_callback(self._on_parameters)

        # Two-argument callbacks: rclpy passes the message info with the time
        # the message was sent. One QueueDelay per topic.
        self._delays = {
            topic: QueueDelay()
            for topic in (
                "/cmd_vel/teleop_raw",
                "/ohho/heartbeat",
                TOPIC_CONTROL_COMMAND,
            )
        }
        self.create_subscription(
            Twist,
            "/cmd_vel/teleop_raw",
            lambda msg, info: self._twist_cb(
                msg, self._due_time("/cmd_vel/teleop_raw", info)
            ),
            10,
        )
        self.create_subscription(
            JointState,
            "/arm/joint_commands/teleop_raw",
            self._joint_cb,
            10,
        )
        self.create_subscription(
            JointState, "/arm/joint_states", self._joint_state_cb, 10
        )
        self.create_subscription(
            Empty,
            "/ohho/heartbeat",
            lambda msg, info: self._heartbeat_cb(
                msg, self._due_time("/ohho/heartbeat", info)
            ),
            10,
        )
        # In-repo publishers use the default volatile depth-10 QoS, which does
        # not replay the last Bool to this new subscription. Transient-local
        # here would not connect to those publishers. The gate starts latched.
        self.create_subscription(Bool, "/emergency_stop", self._estop_cb, 10)

        self.create_subscription(String, TOPIC_CONTROL_REQUEST, self._request_cb, 10)
        self.create_subscription(
            String,
            TOPIC_CONTROL_COMMAND,
            lambda msg, info: self._command_cb(
                msg, self._due_time(TOPIC_CONTROL_COMMAND, info)
            ),
            10,
        )

        self._control_pub = self.create_publisher(
            String, TOPIC_CONTROL_STATE, _STATE_QOS
        )
        self._grant_pub = self.create_publisher(String, TOPIC_CONTROL_GRANT, 10)
        self._twist_pub = self.create_publisher(Twist, "/cmd_vel/teleop", 10)
        self._joint_pub = self.create_publisher(
            JointState, "/arm/joint_commands/teleop", 10
        )
        self._state_pub = self.create_publisher(
            String, "/ohho/safety/state", _STATE_QOS
        )
        self.create_service(Trigger, "/ohho/estop_reset", self._reset_cb)
        self.create_timer(
            TICK_PERIOD_S,
            self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )
        self._publish_state(force=True)
        # An injected clock is a unit test. The thread would race those
        # assertions. Production uses the monotonic clock and the thread.
        if self._own_clock:
            self._watchdog_stop = threading.Event()
            self._watchdog = threading.Thread(
                target=self._watchdog_loop,
                name="teleop_safety_watchdog",
                daemon=True,
            )
            self._watchdog.start()
        self.get_logger().info(
            "teleop_safety ceilings "
            f"lin={HARD_MAX_VX} m/s ang={HARD_MAX_WZ} rad/s "
            f"watchdog={CMD_TIMEOUT_S}s tick={TICK_PERIOD_S}s. "
            "Gate starts latched until /ohho/estop_reset. "
            "Clients publish /cmd_vel/teleop_raw and "
            "/arm/joint_commands/teleop_raw."
        )

    def _on_parameters(self, params):
        for param in params:
            if not parameter_change_allowed(param.name, param.value):
                return SetParametersResult(
                    successful=False,
                    reason="teleop_safety caps, watchdogs, and wall-clock are fixed",
                )
        return SetParametersResult(successful=True)

    def _due_time(self, topic, info) -> float:
        """When this message should have been handled, on the gate's clock.

        ``received_timestamp`` cannot be used: CycloneDDS sets it when the node
        reads the message, after the wait in the queue.
        """
        delay = self._delays[topic]
        return self._clock() - delay.waited(
            info.get("source_timestamp"), time.time_ns(), time.monotonic()
        )

    def _twist_cb(self, msg: Twist, due=None) -> None:
        with self._apply_lock:
            now = self._clock() if due is None else due
            if self._desk.held:
                self._desk.note_twist(now)
                self._refuse("/cmd_vel/teleop_raw ignored: someone is in control.")
                return
            self._drive_locked((msg.linear.x, msg.linear.y, msg.angular.z), now)

    def _drive_locked(self, twist, now) -> None:
        """Apply one drive command from whoever may drive now."""
        if not self._desk.admit_twist(twist, now):
            # Still held down from before the change of holder.
            twist = (0.0, 0.0, 0.0)
        if self._clock() - now >= CMD_TIMEOUT_S:
            # It waited in the queue for longer than the timeout.
            self._refuse("Drive command ignored: it arrived too late.")
            twist = (0.0, 0.0, 0.0)
        self._apply_locked(self._gate.command_velocity(*twist, now))

    def _refuse(self, reason: str) -> None:
        """Log a refusal once, until the reason or the holder changes."""
        if reason != self._refusal:
            self._refusal = reason
            self.get_logger().warn(reason)

    def _request_cb(self, msg: String) -> None:
        with self._apply_lock:
            before = self._desk.client
            reply = self._desk.request(msg.data, self._clock())
            if reply.changed:
                self._control_changed_locked(reply.message, before)
            elif not reply.ok:
                self._refuse(f"Control request refused: {reply.message}.")

    def _control_changed_locked(self, message: str, before) -> None:
        self._refusal = None
        self.get_logger().info(f"[Control] {message}")
        event = "control_taken" if self._desk.held else "control_released"
        self._publish_control()
        self._apply_locked(
            self._gate.control_changed(event, self._desk.client or before)
        )

    def _command_cb(self, msg: String, due=None) -> None:
        with self._apply_lock:
            now = self._clock() if due is None else due
            command = self._desk.command(msg.data, now)
            if not command.ok:
                self._refuse(f"Control command ignored: {command.reason}.")
                return
            self._apply_locked(self._gate.heartbeat(now))
            grant = {}
            for field, key in (("mode", "both"), ("base", "base"), ("arm", "arm")):
                if field in command.modes:
                    grant[key] = command.modes[field]
            if command.mission is not None:
                grant["mission"] = command.mission
            if grant:
                out = String()
                out.data = grant_json(**grant)
                self._grant_pub.publish(out)
            if command.twist is not None:
                self._drive_locked(tuple(command.twist), now)
            if command.joints is not None:
                self._apply_locked(
                    self._gate.command_joints(
                        list(command.joints), list(command.joints.values()), now
                    )
                )

    def _joint_cb(self, msg: JointState) -> None:
        with self._apply_lock:
            if self._desk.held:
                self._refuse(
                    "/arm/joint_commands/teleop_raw ignored: someone is in control."
                )
                return
            self._apply_locked(
                self._gate.command_joints(
                    list(msg.name),
                    list(msg.position),
                    self._clock(),
                )
            )

    def _joint_state_cb(self, msg: JointState) -> None:
        with self._apply_lock:
            self._gate.note_joint_state(list(msg.name), list(msg.position))

    def _heartbeat_cb(self, _msg: Empty, due=None) -> None:
        with self._apply_lock:
            if self._desk.held:
                # Only the holder's own commands keep hand driving alive.
                return
            now = self._clock() if due is None else due
            self._apply_locked(self._gate.heartbeat(now))

    def _estop_cb(self, msg: Bool) -> None:
        with self._apply_lock:
            self._apply_locked(self._gate.set_emergency_stop(msg.data, self._clock()))

    def _reset_cb(self, _request, response):
        with self._apply_lock:
            outcome = self._gate.reset(self._clock())
            response.success = bool(outcome.ok)
            response.message = outcome.message
            self._apply_locked(outcome)
        return response

    def _watchdog_loop(self) -> None:
        while not self._watchdog_stop.wait(self._next_wait()):
            self._tick()

    def _next_wait(self) -> float:
        """Sleep one tick, or less when the timeout runs out before that."""
        due = self._gate.seconds_to_trip(self._clock())
        return WATCHDOG_TICK_S if due is None else min(due, WATCHDOG_TICK_S)

    def destroy_node(self):
        if self._watchdog_stop is not None:
            self._watchdog_stop.set()
            if self._watchdog is not None:
                self._watchdog.join(timeout=0.2)
        return super().destroy_node()

    def _tick(self) -> None:
        with self._apply_lock:
            before = self._desk.client
            if self._desk.tick(self._clock()):
                self._control_changed_locked("holder went silent; control is free", before)
            self._apply_locked(self._gate.tick(self._clock(), defer_audit=True))

    def _apply_locked(self, outcome) -> None:
        # The twist goes first. Logging and the audit file can block.
        if outcome.twist is not None:
            self._publish_twist(*outcome.twist)
        if outcome.joints:
            self._publish_joints(outcome.joints)
        if outcome.record is not None:
            outcome.record()
        if outcome.log:
            self.get_logger().warn(outcome.log)
        self._publish_state()
        self._publish_control()

    def _publish_control(self) -> None:
        now = self._clock()
        payload = self._desk.state_json()
        if payload == self._last_control and now - self._last_control_pub < 1.0:
            return
        msg = String()
        msg.data = payload
        self._control_pub.publish(msg)
        self._last_control = payload
        self._last_control_pub = now

    def _publish_twist(self, vx: float, vy: float, wz: float) -> None:
        msg = Twist()
        msg.linear.x = float(vx)
        msg.linear.y = float(vy)
        msg.angular.z = float(wz)
        self._twist_pub.publish(msg)

    def _publish_joints(self, joints) -> None:
        msg = JointState()
        msg.name = [name for name, _position in joints]
        msg.position = [float(position) for _name, position in joints]
        self._joint_pub.publish(msg)

    def _publish_state(self, force: bool = False) -> None:
        now = self._clock()
        payload = self._gate.state_json(now)
        due = now - self._last_state_pub >= 1.0
        if not force and payload == self._last_state and not due:
            return
        msg = String()
        msg.data = payload
        self._state_pub.publish(msg)
        self._last_state = payload
        self._last_state_pub = now


def main(args=None):
    rclpy.init(args=args)
    node = TeleopSafety()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
