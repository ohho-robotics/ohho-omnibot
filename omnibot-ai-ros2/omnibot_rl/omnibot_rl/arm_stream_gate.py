"""Pure arm-command gate. No ROS imports.

``arm_cmd_mux`` is a thin wrapper. ``/arm/joint_commands/teleop`` (Quest VR
hand IK and Android joint teleop) is forwarded only while ``/control_mode``
is teleop and ``/emergency_stop`` is clear. Policy (``/arm/joint_commands/policy``,
plus the deprecated alias ``/arm/joint_commands``) and RL arm commands stay
idle until ``/control_mode`` is vla, nav2, or rl_nav. ``/emergency_stop``
blocks every arm source on the same call, stays latched until
``/ohho/estop_reset`` succeeds (see ``stop_latch``), and returns the control
mode to teleop, so autonomy has to be selected again. Base teleop is a separate topic
and is not decided here.

``/arm/control_mode`` sets the arm alone: ``teleop``, ``policy``, ``rl_arm``,
``moveit`` or ``hold``. The base then keeps its own mode, and ``activity`` tells
``cmd_vel_mux`` how far the arm restricts it. The next ``/control_mode``
message sets both parts together again. ``moveit`` can only be selected this
way, so MoveIt never moves the arm because of a base mode.
"""

import json
import math

from omnibot_rl.stop_latch import StopLatch

DEFAULT_CONTROL_MODE = "teleop"
VALID_CONTROL_MODES = ("nav2", "vla", "teleop", "rl_nav")
# The Xbox controller drives the base only. The arm is in teleop meanwhile.
XBOX_CONTROL_MODE = "xbox"
AUTONOMOUS_CONTROL_MODES = ("nav2", "vla", "rl_nav")
# Selectable with /arm/cmd_mode. Teleop is selected by /control_mode only.
ARM_SOURCES = ("policy", "rl_arm")
TELEOP_SOURCE = "teleop"
TOPIC_JOINT_COMMANDS_TELEOP = "/arm/joint_commands/teleop"
TOPIC_JOINT_COMMANDS_POLICY = "/arm/joint_commands/policy"
# Deprecated alias for TOPIC_JOINT_COMMANDS_POLICY. Same gate. One release.
TOPIC_JOINT_COMMANDS_POLICY_ALIAS = "/arm/joint_commands"
TOPIC_JOINT_COMMANDS_RL = "/arm/joint_commands/rl"
TOPIC_JOINT_COMMANDS_MOVEIT = "/arm/joint_commands/moveit"
TOPIC_JOINT_COMMANDS_OUT = "/arm/joint_commands/out"
_VALID_CONTROL = frozenset(VALID_CONTROL_MODES)
_ARM_SOURCES = frozenset(ARM_SOURCES)

MOVEIT_SOURCE = "moveit"
HOLD_MODE = "hold"
ARM_CONTROL_MODES = (TELEOP_SOURCE, "policy", "rl_arm", MOVEIT_SOURCE, HOLD_MODE)

# The arm folded over the top plate. The base may move only slowly, and only
# here while the arm works. Same values as the "carry" state in
# omnibot_moveit_config/config/mecanum_bot.srdf. The gripper is free, so the
# robot can carry something. The fingers stay above the lidar beam (32 cm above
# the floor), or Nav2 would see an obstacle that moves with the robot.
CARRY_POSE = {
    "arm_shoulder_pan": 0.0,
    "arm_shoulder_lift": -1.4,
    "arm_elbow_flex": 1.2,
    "arm_wrist_flex": 0.6,
    "arm_wrist_roll": 0.0,
}
# Folded as well, with the gripper level and the fingers to the sides, so a cup
# stays upright. Same values as the "carry_level" state.
CARRY_LEVEL_POSE = {
    "arm_shoulder_pan": -0.077,
    "arm_shoulder_lift": -1.523,
    "arm_elbow_flex": 0.713,
    "arm_wrist_flex": 0.81,
    "arm_wrist_roll": -1.522,
}
CARRY_POSES = (CARRY_POSE, CARRY_LEVEL_POSE)
CARRY_TOLERANCE_RAD = 0.15
# A command this recent means the arm is working.
WORKING_WINDOW_S = 0.5
# Older joint feedback does not prove where the arm is.
JOINT_STATE_TIMEOUT_S = 0.5


def normalize_control_mode(raw):
    """Return a known ``/control_mode`` value, or None."""
    if not isinstance(raw, str):
        return None
    mode = raw.strip().lower()
    if mode == XBOX_CONTROL_MODE:
        return DEFAULT_CONTROL_MODE
    if mode not in _VALID_CONTROL:
        return None
    return mode


def normalize_arm_mode(raw):
    """Return policy or rl_arm, or None."""
    if not isinstance(raw, str):
        return None
    mode = raw.strip().lower()
    if mode not in _ARM_SOURCES:
        return None
    return mode


class ArmStreamGate:
    """Decides which arm source may be forwarded."""

    VALID_CONTROL_MODES = VALID_CONTROL_MODES

    def __init__(self, arm_mode="policy", control_mode=DEFAULT_CONTROL_MODE):
        self.arm_mode = (
            arm_mode if arm_mode in _ARM_SOURCES else "policy"
        )
        normalized = normalize_control_mode(control_mode)
        self.control_mode = (
            normalized if normalized is not None else DEFAULT_CONTROL_MODE
        )
        self._stop = StopLatch()
        # Set by /arm/control_mode. None means the arm follows /control_mode.
        self.own_mode = None
        self._forwarded_at = None
        self._carry = False
        self._joints_at = None

    @property
    def emergency_stop(self):
        """True from the stop until the reset service has cleared it."""
        return self._stop.latched

    @property
    def active_mode(self):
        """The arm mode in effect: one of ``ARM_CONTROL_MODES``."""
        if self.own_mode is not None:
            return self.own_mode
        if self.control_mode == DEFAULT_CONTROL_MODE:
            return TELEOP_SOURCE
        return self.arm_mode

    def set_own_mode(self, raw):
        """Apply ``/arm/control_mode``. The base keeps its own mode.

        Everything except ``teleop`` and ``hold`` is refused while the
        emergency stop is latched.
        """
        mode = raw.strip().lower() if isinstance(raw, str) else None
        if mode not in ARM_CONTROL_MODES:
            return False
        if self.emergency_stop and mode not in (TELEOP_SOURCE, HOLD_MODE):
            return False
        self.own_mode = mode
        if mode in _ARM_SOURCES:
            self.arm_mode = mode
        return True

    def note_forward(self, now):
        """Record that an arm command was passed on."""
        self._forwarded_at = float(now)

    def note_joint_state(self, names, positions, now):
        """Record measured joints. Names may lack the ``arm_`` prefix."""
        measured = {}
        for name, position in zip(names, positions):
            key = name if name.startswith("arm_") else f"arm_{name}"
            measured[key] = float(position)
        if not all(name in measured for name in CARRY_POSE):
            return
        # A NaN reading compares false, so it is never "in carry".
        self._carry = any(
            all(
                math.fabs(measured[name] - target) <= CARRY_TOLERANCE_RAD
                for name, target in pose.items()
            )
            for pose in CARRY_POSES
        )
        self._joints_at = float(now)

    def working(self, now):
        """True while commands are reaching the arm."""
        last = self._forwarded_at
        return last is not None and float(now) - last < WORKING_WINDOW_S

    def in_carry(self, now):
        """True when fresh feedback puts the arm in a carry pose."""
        at = self._joints_at
        return (
            self._carry and at is not None and float(now) - at < JOINT_STATE_TIMEOUT_S
        )

    def activity_json(self, now):
        """``/arm/activity`` payload, which cmd_vel_mux uses to limit the base."""
        return json.dumps(
            {
                "mode": self.active_mode,
                "split": self.own_mode is not None,
                "working": self.working(now),
                "carry": self.in_carry(now),
            },
            sort_keys=True,
        )

    @classmethod
    def from_default_mode(cls, default_mode):
        """Start in teleop.

        ``default_mode`` selects the arm source used once a human sets an
        autonomous control mode. ``teleop`` (and any unknown value) keeps
        the policy source as that later preference. The teleop joint source
        is forwarded immediately; policy and RL stay held.
        """
        arm_mode = normalize_arm_mode(default_mode)
        if arm_mode is None:
            arm_mode = "policy"
        return cls(arm_mode=arm_mode, control_mode=DEFAULT_CONTROL_MODE)

    def set_control_mode(self, raw):
        """Apply ``/control_mode``. Unknown values are ignored.

        Autonomous modes are refused while the emergency stop is latched.
        A change to vla or nav2 selects the policy arm source. A change to
        rl_nav selects the RL arm source. Repeating the same control mode
        does not clobber a later ``/arm/cmd_mode`` choice. An arm mode set
        alone ends here, because this sets both parts.
        """
        mode = normalize_control_mode(raw)
        if mode is None:
            return False
        if self.emergency_stop and mode != DEFAULT_CONTROL_MODE:
            return False
        changed = mode != self.control_mode or self.own_mode is not None
        self.control_mode = mode
        self.own_mode = None
        if changed and mode == "rl_nav":
            self.arm_mode = "rl_arm"
        elif changed and mode in ("vla", "nav2"):
            self.arm_mode = "policy"
        return True

    def set_arm_mode(self, raw):
        """Apply ``/arm/cmd_mode``. Does not release the teleop hold by itself."""
        mode = normalize_arm_mode(raw)
        if mode is None:
            return False
        self.arm_mode = mode
        return True

    def set_emergency_stop(self, active):
        """Apply ``/emergency_stop``. True latches. False does not release."""
        if self._stop.on_emergency_stop(bool(active)):
            self._enter_stop()

    def note_safety_state(self, raw):
        """Apply ``/ohho/safety/state``, which reports a completed reset."""
        if self._stop.on_safety_state(raw):
            self._enter_stop()

    def _enter_stop(self):
        self.control_mode = DEFAULT_CONTROL_MODE
        self.own_mode = None
        self._forwarded_at = None

    def allows(self, source):
        """True when ``source`` may be forwarded on this cycle.

        Only the source named by ``active_mode`` passes. ``hold`` names no
        source, so the arm driver keeps its last target. Emergency stop blocks
        every source.
        """
        if self.emergency_stop or self.control_mode not in _VALID_CONTROL:
            return False
        return source != HOLD_MODE and source == self.active_mode
