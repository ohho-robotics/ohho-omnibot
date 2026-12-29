# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""No control method may move the robot after a stop until it is reset.

Runs the real TeleopGate with both mux gates. No ROS 2 install required.
"""

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
HYBRID_ROOT = REPO / "omnibot-ros2" / "omnibot_hybrid"
RL_ROOT = REPO / "omnibot-ai-ros2" / "omnibot_rl"

sys.path.insert(0, str(HYBRID_ROOT))
sys.path.insert(0, str(RL_ROOT))

from omnibot_hybrid.stop_latch import StopLatch  # noqa: E402
from omnibot_hybrid.stream_gate import StreamGate  # noqa: E402
from omnibot_hybrid.teleop_gate import TeleopGate  # noqa: E402
from omnibot_rl.arm_stream_gate import ArmStreamGate  # noqa: E402

LATCHED = '{"armed": false, "latched": true, "reason": "estop"}'
CLEAR = '{"armed": true, "latched": false, "reason": ""}'
STARTUP = '{"armed": false, "latched": true, "reason": "startup"}'

# control mode -> (base source, arm source, arm mode)
METHODS = {
    "teleop": ("teleop", "teleop", "policy"),
    "nav2": ("nav2", "policy", "policy"),
    "vla": ("vla", "policy", "policy"),
    "rl_nav": ("rl_nav", "rl_arm", "rl_arm"),
}


def test_the_three_copies_are_identical():
    source = (HYBRID_ROOT / "omnibot_hybrid" / "stop_latch.py").read_text("utf-8")
    for copy in (
        RL_ROOT / "omnibot_rl" / "stop_latch.py",
        REPO / "omnibot-ros2" / "omnibot_driver" / "scripts" / "stop_latch.py",
    ):
        assert copy.read_text("utf-8") == source, copy


def test_both_copies_of_the_control_grant_are_identical():
    source = HYBRID_ROOT / "omnibot_hybrid" / "control_grant.py"
    copy = RL_ROOT / "omnibot_rl" / "control_grant.py"
    assert copy.read_text("utf-8") == source.read_text("utf-8")


class Robot:
    """The safety gate and both muxes, wired by the topics they share."""

    def __init__(self, tmp_path):
        self.now = 0.0
        self.gate = TeleopGate(clock=lambda: self.now, audit_dir=tmp_path)
        self.base = StreamGate()
        self.arm = ArmStreamGate()
        self.share_state()
        assert self.reset()

    def share_state(self):
        state = self.gate.state_json(self.now)
        self.base.note_safety_state(state)
        self.arm.note_safety_state(state)

    def stop_topic(self, active):
        self.now += 0.1
        self.gate.set_emergency_stop(active, self.now)
        self.base.set_emergency_stop(active)
        self.arm.set_emergency_stop(active)
        self.share_state()

    def reset(self):
        self.now += 0.1
        ok = self.gate.reset(self.now).ok
        self.share_state()
        return ok

    def select(self, mode):
        self.base.set_mode(mode)
        self.arm.set_control_mode(mode)
        self.arm.set_arm_mode(METHODS[mode][2])

    def moving(self):
        base = [s for s in ("teleop", "nav2", "vla", "rl_nav") if self.base.base_allows(s)]
        arm = [s for s in ("teleop", "policy", "rl_arm") if self.arm.allows(s)]
        return base + arm


@pytest.mark.parametrize("mode", METHODS)
def test_no_method_moves_after_release_until_reset(tmp_path, mode):
    robot = Robot(tmp_path)
    robot.select(mode)
    base_source, arm_source, _ = METHODS[mode]
    assert robot.moving() == [base_source, arm_source]
    robot.base.take_base_stop()

    robot.stop_topic(True)
    assert robot.base.take_base_stop() is True
    assert robot.moving() == []

    # Letting go of the button is not a reset.
    robot.stop_topic(False)
    assert robot.moving() == []
    for attempt in METHODS:
        robot.select(attempt)
        assert robot.moving() == []

    assert robot.reset() is True
    # Only hand driving comes back, and only through its own gate.
    assert robot.moving() == ["teleop", "teleop"]
    robot.select(mode)
    assert robot.moving() == [base_source, arm_source]


def test_reset_is_refused_while_the_button_is_held(tmp_path):
    robot = Robot(tmp_path)
    robot.stop_topic(True)
    assert robot.reset() is False
    assert robot.moving() == []


def test_late_clear_report_from_before_the_stop_does_not_release():
    latch = StopLatch()
    latch.on_emergency_stop(True)
    latch.on_emergency_stop(False)
    latch.on_safety_state(CLEAR)
    assert latch.latched is True
    latch.on_safety_state(LATCHED)
    latch.on_safety_state(CLEAR)
    assert latch.latched is False


def test_reset_report_may_arrive_before_the_false_that_preceded_it():
    latch = StopLatch()
    latch.on_emergency_stop(True)
    latch.on_safety_state(LATCHED)
    latch.on_safety_state(CLEAR)
    assert latch.latched is True
    latch.on_emergency_stop(False)
    assert latch.latched is False


def test_new_stop_after_a_pending_reset_needs_its_own_reset():
    latch = StopLatch()
    latch.on_emergency_stop(True)
    latch.on_safety_state(LATCHED)
    latch.on_safety_state(CLEAR)
    latch.on_emergency_stop(True)
    latch.on_emergency_stop(False)
    assert latch.latched is True


def test_repeated_stop_message_does_not_block_the_reset():
    latch = StopLatch()
    assert latch.on_emergency_stop(True) is True
    latch.on_safety_state(LATCHED)
    assert latch.on_emergency_stop(True) is False
    latch.on_emergency_stop(False)
    latch.on_safety_state(CLEAR)
    assert latch.latched is False


def test_node_that_starts_late_learns_about_the_stop():
    latch = StopLatch()
    assert latch.on_safety_state(LATCHED) is True
    assert latch.latched is True
    latch.on_safety_state(CLEAR)
    assert latch.latched is False


def test_startup_latch_is_for_hand_driving_only():
    latch = StopLatch()
    assert latch.on_safety_state(STARTUP) is False
    assert latch.latched is False


@pytest.mark.parametrize(
    "raw", ["", "not json", "[]", "null", None, "{}", '{"latched": "false"}', '{"latched": 0}']
)
def test_unreadable_state_never_releases(raw):
    latch = StopLatch()
    latch.on_emergency_stop(True)
    latch.on_safety_state(LATCHED)
    latch.on_emergency_stop(False)
    latch.on_safety_state(raw)
    assert latch.latched is True
