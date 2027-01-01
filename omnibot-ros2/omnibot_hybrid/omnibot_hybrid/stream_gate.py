"""Pure base-velocity gate. No ROS imports.

``cmd_vel_mux`` is a thin wrapper. Autonomous sources (nav2, vla, rl_nav)
are not forwarded while the mode is teleop. The teleop source is forwarded
in teleop mode. Switching between any two different modes marks one zero
Twist to publish in that same call. Raising emergency stop blocks every
source and marks one zero Twist to publish in that same call. The stop
stays latched until ``/ohho/estop_reset`` succeeds (see ``stop_latch``), and
it returns the mode to teleop, so autonomy has to be selected again.

After a source has been forwarded, ``poll_staleness`` reports once when that
active source has been silent for ``source_timeout_s``. The wrapper publishes
one zero Twist for that report. The timeout defaults to 0.3 s. A caller may
shorten it. A longer value is clamped to 0.3 s. Zero, negative, and
non-numeric values stay at 0.3 s so the watchdog cannot be turned off.

Base and arm can have separate modes. ``/control_mode`` sets both, as it always
did, and then this gate behaves as described above. ``/base/control_mode`` sets
the base alone. Once either part has been set alone, the arm limits the base
(see ``base_limit``): the base is locked while the arm works outside its carry
pose, and slowed the rest of the time.
"""

import json
import math

from omnibot_hybrid.stop_latch import StopLatch

DEFAULT_MODE = "teleop"
VALID_MODES = ("nav2", "vla", "teleop", "rl_nav", "xbox")
# A person drives. "teleop" is the tablet, headset or website, "xbox" the
# controller on the robot. The arm is in teleop in both.
HAND_MODES = ("teleop", "xbox")
AUTONOMOUS_MODES = ("nav2", "vla", "rl_nav")
_VALID = frozenset(VALID_MODES)
# Held: no source is forwarded. Only the base-alone topic can select it.
HOLD_MODE = "hold"

LIMIT_FREE = "free"
LIMIT_SLOW = "slow"
LIMIT_LOCKED = "locked"
# Base ceiling while the arm has its own mode. Half the hand-driving ceiling.
# Not yet tested for tipping on the real robot.
SLOW_MAX_LINEAR = 0.10
SLOW_MAX_ANGULAR = 0.50
# arm_cmd_mux reports at 10 Hz. Without a fresh report the base stays locked.
ARM_REPORT_TIMEOUT_S = 0.5

# Ceiling is the default on purpose. A longer timeout leaves a dropped
# source's last twist on the base for longer.
DEFAULT_SOURCE_TIMEOUT_S = 0.3


def normalize_mode(raw):
    """Return a known mode, or None when ``raw`` is not one."""
    if not isinstance(raw, str):
        return None
    mode = raw.strip().lower()
    if mode not in _VALID:
        return None
    return mode


def resolve_source_timeout_s(raw):
    """Return ``(seconds, warning)``.

    ``warning`` is None when ``raw`` is already a finite number in
    ``(0, DEFAULT_SOURCE_TIMEOUT_S]``. Every other value resolves to the
    default so the watchdog stays armed, and ``warning`` explains that.
    """
    default = DEFAULT_SOURCE_TIMEOUT_S
    if (
        isinstance(raw, bool)
        or not isinstance(raw, (int, float))
        or not math.isfinite(raw)
    ):
        return default, (
            f'Invalid source_timeout_s "{raw}" — using {default:.3f}s. '
            "The staleness timeout cannot be disabled."
        )
    value = float(raw)
    if value <= 0.0:
        return default, (
            f"source_timeout_s {value:.3f}s is not positive — using {default:.3f}s. "
            "The staleness timeout cannot be disabled."
        )
    if value > default:
        return default, (
            f"source_timeout_s {value:.3f}s exceeds {default:.3f}s — "
            f"clamped to {default:.3f}s."
        )
    return value, None


class StreamGate:
    """Decides which base source may be forwarded."""

    def __init__(self, mode=DEFAULT_MODE, source_timeout_s=DEFAULT_SOURCE_TIMEOUT_S):
        normalized = normalize_mode(mode)
        self.mode = normalized if normalized is not None else DEFAULT_MODE
        self._stop = StopLatch()
        self._base_stop = False
        self.source_timeout_s, self.source_timeout_warning = resolve_source_timeout_s(
            source_timeout_s
        )
        self._last_forward_s = {}
        self._stale_zeroed = set()
        self.split = False
        self._arm = None
        self._arm_at = 0.0
        self._was_locked = False

    @property
    def emergency_stop(self):
        """True from the stop until the reset service has cleared it."""
        return self._stop.latched

    def set_mode(self, raw):
        """Apply a ``/control_mode`` string, which sets base and arm together.

        Unknown values are ignored. Autonomous modes are refused while the
        emergency stop is latched.
        """
        mode = normalize_mode(raw)
        if mode is None:
            return False
        if self.emergency_stop and mode != DEFAULT_MODE:
            return False
        self.split = False
        self._select(mode)
        return True

    def set_base_mode(self, raw):
        """Apply a ``/base/control_mode`` string. The arm keeps its own mode."""
        mode = raw.strip().lower() if isinstance(raw, str) else None
        if mode != HOLD_MODE:
            mode = normalize_mode(raw)
        if mode is None:
            return False
        if self.emergency_stop and mode not in (DEFAULT_MODE, HOLD_MODE):
            return False
        self.split = True
        self._select(mode)
        return True

    def _select(self, mode):
        previous = self.mode
        self.mode = mode
        # Switching between any two different modes must zero the latched base
        # command in this same call (one cycle), not on a later timer.
        if mode != previous:
            self._base_stop = True

    def note_arm_report(self, raw, now):
        """Apply ``/arm/activity``. Unreadable reports are ignored."""
        try:
            report = json.loads(raw)
        except (TypeError, ValueError):
            return
        if not isinstance(report, dict):
            return
        if not all(isinstance(report.get(k), bool) for k in ("split", "working", "carry")):
            return
        self._arm = report
        self._arm_at = float(now)

    def base_limit(self, now):
        """How far the arm restricts the base on this cycle."""
        arm = self._arm
        stale = arm is None or float(now) - self._arm_at >= ARM_REPORT_TIMEOUT_S
        # One mux can miss a mode message that the other one got. Then the modes
        # are separate in fact, whatever was asked for.
        by_hand = self.mode in HAND_MODES
        disagree = not stale and (arm.get("mode") == DEFAULT_MODE) != by_hand
        if not self.split and not (arm and arm["split"]) and not disagree:
            return LIMIT_FREE
        if stale:
            return LIMIT_LOCKED
        if by_hand and arm.get("mode") == DEFAULT_MODE:
            # One person moves both by hand, as with /control_mode teleop.
            return LIMIT_FREE
        if arm["working"] and not arm["carry"]:
            return LIMIT_LOCKED
        return LIMIT_SLOW

    def poll_lock(self, now):
        """True once when the base becomes locked, so it is zeroed at once."""
        locked = self.base_limit(now) == LIMIT_LOCKED
        rising = locked and not self._was_locked
        self._was_locked = locked
        return rising

    def slow(self, vx, vy, wz):
        """Scale a command to the shared ceiling and keep its direction."""
        linear = math.hypot(vx, vy)
        scale = min(
            1.0,
            SLOW_MAX_LINEAR / linear if linear > 0.0 else 1.0,
            SLOW_MAX_ANGULAR / abs(wz) if wz else 1.0,
        )
        return vx * scale, vy * scale, wz * scale

    def set_emergency_stop(self, active):
        """Apply ``/emergency_stop``. True latches. False does not release."""
        if self._stop.on_emergency_stop(bool(active)):
            self._enter_stop()

    def note_safety_state(self, raw):
        """Apply ``/ohho/safety/state``, which reports a completed reset."""
        if self._stop.on_safety_state(raw):
            self._enter_stop()

    def _enter_stop(self):
        self.mode = DEFAULT_MODE
        self.split = False
        self._base_stop = True

    def take_base_stop(self):
        """True once when this call must publish a zero Twist, then clears."""
        stop = self._base_stop
        self._base_stop = False
        return stop

    def base_allows(self, source):
        """True when ``source`` may be forwarded on this cycle."""
        if self.emergency_stop:
            return False
        return source == self.mode

    def note_forward(self, source, now):
        """Record a command forwarded from the active ``source`` at ``now``."""
        if source != self.mode:
            return
        self._last_forward_s[source] = float(now)
        self._stale_zeroed.discard(source)

    def poll_staleness(self, now):
        """True once when the active source has been silent for the timeout.

        False before the first forwarded command, while the silence is still
        inside the window, and on later polls in the same silence. A new
        ``note_forward`` for that source arms the next silence.
        """
        source = self.mode
        last = self._last_forward_s.get(source)
        if last is None or source in self._stale_zeroed:
            return False
        if (float(now) - last) < self.source_timeout_s:
            return False
        self._stale_zeroed.add(source)
        return True
