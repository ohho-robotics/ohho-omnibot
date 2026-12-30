"""One person in control at a time. No ROS imports.

``teleop_safety`` wraps this. A client claims control and gets a ticket. Each
command it then sends carries that ticket and a rising sequence number, so a
command from an earlier holder, or one that arrives late, is ignored.

Rules
-----
- ``claim`` works only while nobody else holds control. ``take`` takes it over.
- Control is freed when the holder sends nothing for ``LEASE_S``. Hand driving
  has already stopped by then: its own limit is 300 ms.
- A change of holder never changes a mode. An autonomous step keeps running.
- After a change of holder, hand driving stays at zero until the new stream
  has been at rest once. Nobody inherits a stick that is already pushed.
- Stopping is not covered here on purpose. Anyone can publish
  ``/emergency_stop`` or ``/mission/cancel``.

The ticket prevents mix-ups between people. It is not a password: everyone who
can read ``/ohho/control/state`` can see it. Who may connect at all is decided
by the robot link.
"""

import json
import math

TOPIC_CONTROL_REQUEST = "/ohho/control/request"
TOPIC_CONTROL_COMMAND = "/ohho/control/command"

LEASE_S = 10.0
REST_S = 0.3
MAX_TEXT = 64
# Room for a whole task plan (see omnibot_autonomy).
MAX_MISSION = 20000
ACTIONS = ("claim", "take", "release")
MODE_FIELDS = ("mode", "base", "arm")


def _document(raw):
    try:
        document = json.loads(raw)
    except (TypeError, ValueError):
        return None
    return document if isinstance(document, dict) else None


def _text(value, limit=MAX_TEXT):
    if not isinstance(value, str):
        return None
    text = value.strip()
    return text if 0 < len(text) <= limit else None


def _integer(value):
    return value if isinstance(value, int) and not isinstance(value, bool) else None


def _finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return math.isfinite(value)


class Reply:
    """Result of a request. ``changed`` means the holder is different now."""

    def __init__(self, ok, message, changed=False):
        self.ok = ok
        self.message = message
        self.changed = changed


class Command:
    """One accepted command, or a rejection with a ``reason``."""

    def __init__(self, reason=None, twist=None, joints=None, modes=None, mission=None):
        self.reason = reason
        self.twist = twist
        self.joints = joints
        self.modes = modes or {}
        self.mission = mission

    @property
    def ok(self):
        return self.reason is None


class ControlDesk:
    """Tracks the holder, the ticket, and the last sequence number."""

    def __init__(self, first_ticket):
        # Callers pass wall-clock seconds, so a ticket from before a restart
        # cannot match a new one.
        self._next_ticket = int(first_ticket)
        self.client = None
        self.name = ""
        self.ticket = None
        self._last_seq = -1
        self._last_heard = 0.0
        self._rest_needed = False
        self._last_twist = None

    @property
    def held(self):
        return self.client is not None

    def state_json(self):
        """Payload for ``/ohho/control/state``."""
        return json.dumps(
            {
                "held": self.held,
                "client": self.client,
                "name": self.name,
                "ticket": self.ticket,
                "lease_s": LEASE_S,
            },
            sort_keys=True,
        )

    def request(self, raw, now):
        """Apply a ``/ohho/control/request`` JSON string."""
        document = _document(raw)
        if document is None:
            return Reply(False, "control request is not a JSON object")
        client = _text(document.get("client"))
        action = document.get("action")
        if client is None or action not in ACTIONS:
            return Reply(False, f"control request needs a client and one of {ACTIONS}")
        if action == "release":
            if client != self.client:
                return Reply(False, "only the holder can release control")
            self._set_holder(None, "", now)
            return Reply(True, "control released", changed=True)
        if client == self.client:
            self._last_heard = now
            return Reply(True, "already in control")
        if self.held and action == "claim":
            return Reply(False, "someone else is in control")
        taken = self.held
        self._set_holder(client, _text(document.get("name")) or client, now)
        return Reply(True, "control taken over" if taken else "in control", changed=True)

    def command(self, raw, now):
        """Check a ``/ohho/control/command`` JSON string.

        Every accepted command, even an empty one, keeps control and counts as
        a heartbeat. A malformed field rejects the whole command.
        """
        document = _document(raw)
        if document is None:
            return Command("not_json")
        if not self.held or document.get("client") != self.client:
            return Command("not_in_control")
        if _integer(document.get("ticket")) != self.ticket:
            return Command("old_ticket")
        seq = _integer(document.get("seq"))
        if seq is None or seq <= self._last_seq:
            return Command("old_sequence")
        twist = document.get("twist")
        if twist is not None and not (
            isinstance(twist, list) and len(twist) == 3 and all(map(_finite, twist))
        ):
            return Command("bad_twist")
        joints = document.get("joints")
        if joints is not None and not (
            isinstance(joints, dict) and joints and all(map(_finite, joints.values()))
        ):
            return Command("bad_joints")
        modes = {}
        for key in MODE_FIELDS:
            if document.get(key) is not None:
                modes[key] = _text(document[key])
                if modes[key] is None:
                    return Command("bad_mode")
        mission = document.get("mission")
        if mission is not None:
            mission = _text(mission, MAX_MISSION)
            if mission is None:
                return Command("bad_mission")
        self._last_seq = seq
        self._last_heard = now
        return Command(twist=twist, joints=joints, modes=modes, mission=mission)

    def tick(self, now):
        """True once when a silent holder has lost control."""
        if not self.held or now - self._last_heard < LEASE_S:
            return False
        self._set_holder(None, "", now)
        return True

    def note_twist(self, now):
        """Remember an ignored drive command, so its stream is not at rest."""
        self._last_twist = now

    def admit_twist(self, twist, now):
        """False until the stream has rested once after a change of holder."""
        last, self._last_twist = self._last_twist, now
        if not self._rest_needed:
            return True
        at_rest = last is None or now - last >= REST_S
        if at_rest or not any(twist):
            self._rest_needed = False
        return not self._rest_needed

    def _set_holder(self, client, name, now):
        self.client = client
        self.name = name
        self.ticket = None
        if client is not None:
            self.ticket = self._next_ticket
            self._next_ticket += 1
        self._last_seq = -1
        self._last_heard = now
        self._rest_needed = True
