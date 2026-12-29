"""Emergency-stop latch shared by every node that can pass motion on.

No ROS imports. ``/emergency_stop`` true latches. Publishing false does not
release it. The latch releases only after ``teleop_safety`` reports on
``/ohho/safety/state`` that its own latch went from set to clear, which only
the ``/ohho/estop_reset`` service does, and only while ``/emergency_stop`` is
false.

Two subscriptions have no ordering between them, so a "clear" report counts
only after a "latched" report has arrived for this stop. A late report from
before the stop therefore cannot release it. When ``teleop_safety`` is not
running there is nothing to report a reset, and the node stays stopped until
it is restarted.

This file is copied, byte for byte, into ``omnibot_rl`` and
``omnibot_driver`` so those packages do not have to depend on
``omnibot_hybrid``. ``test_stop_latch.py`` fails if the copies differ.
"""

import json

TOPIC_EMERGENCY_STOP = "/emergency_stop"
TOPIC_SAFETY_STATE = "/ohho/safety/state"


class StopLatch:
    """Holds a stop until the reset service has cleared it."""

    def __init__(self):
        self.latched = False
        self._asserted = False
        self._gate_latched_seen = False
        self._gate_cleared = False

    def on_emergency_stop(self, active):
        """Apply ``/emergency_stop``. True when this call latched the stop."""
        if not active:
            self._asserted = False
            self._try_release()
            return False
        self._asserted = True
        if self._gate_cleared or not self.latched:
            # A new stop needs its own reset.
            self._gate_latched_seen = False
        self._gate_cleared = False
        rising = not self.latched
        self.latched = True
        return rising

    def on_safety_state(self, raw):
        """Apply a ``/ohho/safety/state`` JSON string.

        True when this call latched the stop. That happens when this node
        started after the stop, or missed the ``/emergency_stop`` message.
        The ``startup`` latch belongs to hand driving only and is not copied.
        """
        try:
            document = json.loads(raw)
        except (TypeError, ValueError):
            return False
        if not isinstance(document, dict):
            return False
        gate_latched = document.get("latched")
        if gate_latched is True:
            rising = not self.latched and document.get("reason") == "estop"
            if rising:
                self.latched = True
            if self.latched:
                self._gate_latched_seen = True
                self._gate_cleared = False
            return rising
        if gate_latched is False and self.latched and self._gate_latched_seen:
            self._gate_cleared = True
            self._try_release()
        return False

    def _try_release(self):
        if self._gate_cleared and not self._asserted:
            self.latched = False
            self._gate_latched_seen = False
            self._gate_cleared = False
