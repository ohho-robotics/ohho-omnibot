"""Did it work? Success checks from measurements. No ROS imports.

The gripper itself tells whether it holds something: fingers told to close
stop early on an object, and close fully on nothing.
"""

import math

from omnibot_autonomy.manager import Outcome

# arm_gripper: 0.8 rad is open, -0.1 rad is closed.
EMPTY_BELOW_RAD = 0.0
OPEN_ABOVE_RAD = 0.5
STILL_RAD = 0.02
STILL_S = 1.0
LIFTED_M = 0.03
PLACED_SIDE_M = 0.05
PLACED_HEIGHT_M = 0.03

HELD_TEXT = "Held: the gripper stopped before fully closing"
EMPTY_TEXT = "the fingers closed on nothing"


def holding(gripper):
    """True when closed fingers are kept apart by something."""
    return EMPTY_BELOW_RAD < gripper < OPEN_ABOVE_RAD


class PickCheck:
    """Watches a method that decides by itself when to close the gripper."""

    def __init__(self):
        self._opened = False
        self._still_from = None
        self._still_at = 0.0

    def update(self, gripper, lifted, now):
        """``lifted`` is None when nothing tracks the object."""
        if gripper > OPEN_ABOVE_RAD:
            self._opened = True
            self._still_from = None
            return None
        if self._still_from is None or abs(gripper - self._still_from) > STILL_RAD:
            self._still_from, self._still_at = gripper, now
            return None
        if not self._opened or now - self._still_at < STILL_S:
            return None
        if gripper <= EMPTY_BELOW_RAD:
            return Outcome(False, EMPTY_TEXT)
        if lifted is False:
            return None
        return Outcome(True, HELD_TEXT + (" and it was lifted" if lifted else ""))


def lifted(object_z, surface_top, height):
    """Is the object off its surface? Heights above the floor, in metres."""
    return object_z - (surface_top + height / 2.0) > LIFTED_M


def placed(position, target, surface_top, height):
    """Compare a tracked object with where it had to go. All in the map frame."""
    side = math.hypot(position[0] - target[0], position[1] - target[1])
    up = position[2] - (surface_top + height / 2.0)
    if side <= PLACED_SIDE_M and abs(up) <= PLACED_HEIGHT_M:
        return Outcome(True, f"It stands {side * 100:.0f} cm from the target")
    # Trying again would only grab at empty air.
    return Outcome(
        False,
        f"it ended up {side * 100:.0f} cm to the side and {up * 100:+.0f} cm in height",
        fatal=True,
    )


def pick_warning(heard):
    """What pick_warning_node says about the running pick. None when it is not watching.

    For people to read. Nothing in the manager acts on it.
    """
    if not isinstance(heard, dict) or not (heard.get("loaded") and heard.get("active")):
        return None
    return {
        "warning": heard.get("warning") is True,
        "risk": heard.get("risk"),
        "limit": heard.get("limit"),
        "warned_at_s": heard.get("warned_at_s"),
    }
