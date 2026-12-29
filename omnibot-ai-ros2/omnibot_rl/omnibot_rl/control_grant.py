"""Who may change the control mode. Shared by every node that obeys one.

No ROS imports. ``teleop_safety`` owns control of the robot (see
``control_desk``) and reports it on ``/ohho/control/state``. While a person
holds control, the open mode topics (``/control_mode``, ``/base/control_mode``,
``/arm/control_mode``, ``/arm/cmd_mode``) and ``/mission/command`` are ignored.
Changes then arrive on ``/ohho/control/grant``, which only robot-side nodes
publish. While nobody holds control the open topics work as they always did.

This file is copied, byte for byte, into ``omnibot_rl`` so that package does
not have to depend on ``omnibot_hybrid``. ``test_stop_latch.py`` fails if the
copies differ.
"""

import json

TOPIC_CONTROL_STATE = "/ohho/control/state"
TOPIC_CONTROL_GRANT = "/ohho/control/grant"
# both: one mode for base and arm. base, arm: one part. arm_source: the
# policy or rl_arm preference. mission: a mission_planner command.
GRANT_KEYS = ("both", "base", "arm", "arm_source", "mission")


def _document(raw):
    try:
        document = json.loads(raw)
    except (TypeError, ValueError):
        return {}
    return document if isinstance(document, dict) else {}


def parse_grant(raw):
    """Return the known string fields of a grant. Empty when there are none."""
    document = _document(raw)
    return {
        key: document[key] for key in GRANT_KEYS if isinstance(document.get(key), str)
    }


def grant_json(**fields):
    """Build a ``/ohho/control/grant`` payload."""
    return json.dumps(fields, sort_keys=True)


class ControlLock:
    """True while a person holds control, so open topics must be ignored."""

    def __init__(self):
        self.held = False

    def on_state(self, raw):
        """Apply ``/ohho/control/state``. Unreadable reports change nothing."""
        held = _document(raw).get("held")
        if isinstance(held, bool):
            self.held = held
