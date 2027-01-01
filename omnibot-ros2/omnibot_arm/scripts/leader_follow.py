"""Decides when the leader arm may command the follower. No ROS imports.

leader_teleop_node is a thin wrapper. It sends commands to teleop_safety,
which still applies the joint limits, the 0.15 rad step, the heartbeat and the
emergency stop. This module only holds commands back:

- Following starts once every joint of both arms has matched for a second.
- It stops when teleop_safety is not armed, on an emergency stop, when arm
  torque is off, outside teleop mode, when either arm goes quiet, or when the
  follower falls far behind the leader.
- After any stop the poses must match again. Otherwise the follower would
  rush to wherever the leader was moved in the meantime.
"""

import json
import math

from arm_safety import MAX_JOINT_DELTA_RAD

START_TOLERANCE_RAD = 0.1
START_HOLD_SEC = 1.0
STALE_SEC = 0.2
# teleop_safety limits each message to 0.15 rad, so the message rate sets the
# top speed. The leader is read at 100 Hz. 20 Hz keeps that at 3 rad/s.
COMMAND_SEC = 0.05
MAX_LAG_RAD = 0.5
# Modes arm_cmd_mux accepts. It ignores anything else, and so does this.
CONTROL_MODES = ("teleop", "vla", "nav2", "rl_nav")
# The Xbox controller drives the base. The arm is in teleop meanwhile.
XBOX_MODE = "xbox"
# The follower gripper stops on an object while the leader keeps closing.
GRIPPER = "arm_gripper"


class LeaderFollow:
    def __init__(self, joint_names, start_tolerance_rad=START_TOLERANCE_RAD):
        tolerance = float(start_tolerance_rad)
        if not math.isfinite(tolerance) or tolerance <= 0.0:
            raise ValueError("start_tolerance_rad must be above 0")
        # Never start further apart than one driver step.
        self.start_tolerance_rad = min(tolerance, MAX_JOINT_DELTA_RAD)
        self.joint_names = list(joint_names)
        self.following = False
        self.reason = "waiting for the leader arm"
        self._leader = None
        self._leader_time = None
        self._follower = None
        self._follower_time = None
        self._matched_since = None
        self._sent_time = None
        self._armed = False
        self._estop = False
        self._stop_latched = False
        # arm_driver_node also starts with torque allowed.
        self._torque = True
        self._mode = "teleop"

    # -- inputs ---------------------------------------------------------------

    def on_safety_state(self, payload):
        """/ohho/safety/state JSON. Anything unreadable counts as not armed."""
        try:
            state = json.loads(payload)
            self._armed = state["armed"] is True
            self._stop_latched = (
                state.get("latched") is True and state.get("reason") == "estop"
            )
        except (AttributeError, KeyError, TypeError, ValueError):
            self._armed = False
        if self._stop_latched:
            self._mode = "teleop"
        self._stop_if_blocked()

    def on_emergency_stop(self, active):
        self._estop = bool(active)
        if self._estop:
            self._torque = False
            self._mode = "teleop"
        self._stop_if_blocked()

    def on_arm_enable(self, enable):
        """Same rule as ArmSafety: an enable during the stop is not remembered."""
        self._torque = bool(enable) and not self._estop
        self._stop_if_blocked()

    def on_control_mode(self, mode):
        """Same rule as arm_cmd_mux: a stop returns the mode to teleop, and
        the other modes are refused until it is reset."""
        mode = str(mode).strip().lower()
        if mode == XBOX_MODE:
            mode = "teleop"
        stopped = self._estop or self._stop_latched
        if mode in CONTROL_MODES and not (stopped and mode != "teleop"):
            self._mode = mode
        self._stop_if_blocked()

    def on_follower(self, names, positions, now):
        pose = self._pose(names, positions)
        if pose is not None:
            self._follower, self._follower_time = pose, now

    def on_leader(self, names, positions, now):
        """Return the positions to command, or None to send nothing."""
        pose = self._pose(names, positions)
        if pose is None:
            return None
        self._leader, self._leader_time = pose, now
        self.tick(now)
        if not self.following:
            return None
        if self._sent_time is not None and now - self._sent_time < COMMAND_SEC - 1e-6:
            return None
        self._sent_time = now
        return list(pose)

    # -- decision -------------------------------------------------------------

    def leader_fresh(self, now):
        return self._fresh(self._leader_time, now)

    def tick(self, now):
        """Re-check everything. Call often, so silence is noticed too."""
        blocked = self._blocked(now)
        if blocked is None:
            limit = MAX_LAG_RAD if self.following else self.start_tolerance_rad
            blocked = self._too_far(limit)
        if blocked is not None:
            self._stop(blocked)
            return
        if self.following:
            return
        if self._matched_since is None:
            self._matched_since = now
        if now - self._matched_since >= START_HOLD_SEC:
            self.following = True
            self.reason = "following the leader arm"
        else:
            self.reason = "poses match, hold still"

    def _blocked(self, now=None):
        if self._estop:
            return "emergency stop is active"
        if not self._torque:
            return "arm torque is off, publish /arm/enable true"
        if self._mode != "teleop":
            return f"control mode is {self._mode}, not teleop"
        if not self._armed:
            return (
                "teleop_safety is not armed, it needs /ohho/heartbeat and "
                "/ohho/estop_reset"
            )
        if now is None:
            return None
        if not self._fresh(self._leader_time, now):
            return "no recent leader arm position"
        if not self._fresh(self._follower_time, now):
            return "no recent follower arm position"
        return None

    def _stop_if_blocked(self):
        blocked = self._blocked()
        if blocked is not None:
            self._stop(blocked)

    def _stop(self, reason):
        self.following = False
        self._matched_since = None
        self.reason = reason

    def _too_far(self, limit):
        far = [
            f"{name} by {abs(lead - follow):.2f} rad"
            for name, lead, follow in zip(
                self.joint_names, self._leader, self._follower
            )
            if abs(lead - follow) > limit
            and not (self.following and name == GRIPPER)
        ]
        if not far:
            return None
        return "leader and follower poses differ: " + ", ".join(far)

    @staticmethod
    def _fresh(stamp, now):
        return stamp is not None and now - stamp <= STALE_SEC

    def _pose(self, names, positions):
        """Positions in joint order, or None unless complete and finite."""
        if len(names) != len(positions):
            return None
        given = dict(zip(names, positions))
        try:
            pose = [float(given[name]) for name in self.joint_names]
        except (KeyError, TypeError, ValueError):
            return None
        return pose if all(math.isfinite(value) for value in pose) else None
