"""A joint missing from a JointState is never recorded as 0.0.

0.0 is a real arm position, so writing it for a joint nobody reported puts a
false pose into the training data. The recorder holds the last value it knows
for that joint, and skips frames while it has none.
"""

from __future__ import annotations

import os
import sys
import types

import numpy as np
import pytest

_TEST_DIR = os.path.abspath(os.path.dirname(__file__))
if _TEST_DIR not in sys.path:
    sys.path.insert(0, _TEST_DIR)

from test_vr_action import ARM, FOLLOWER, JOINT_NAMES, _feed_robot, _feed_teleop, _vr_node
from test_record_session import _call

MISSING = 2  # arm_elbow_flex
PARTIAL_NAMES = [name for index, name in enumerate(JOINT_NAMES) if index != MISSING]


def _msg(names, positions):
    return types.SimpleNamespace(
        name=list(names), position=[float(value) for value in positions]
    )


def _partial(values):
    """The message with the elbow left out."""
    return _msg(PARTIAL_NAMES, np.delete(values, MISSING))


def _record(node):
    """Record one tick. Returns the new frame, or None if it was skipped."""
    before = len(node.session.pending_frames())
    node._record_frame()
    frames = node.session.pending_frames()
    return frames[-1] if len(frames) > before else None


@pytest.fixture
def leader(tmp_path):
    with _vr_node(tmp_path, action_source="leader") as (node, _mod):
        node._ohho_rec = None
        assert _call(node, "/ohho/record/start").success is True
        yield node


@pytest.fixture
def vr(tmp_path):
    with _vr_node(tmp_path) as (node, _mod):
        assert _call(node, "/ohho/record/start").success is True
        yield node


def _expected_hold(first, second):
    expected = np.array(second, dtype=np.float32)
    expected[MISSING] = first[MISSING]
    return expected


def test_missing_joint_holds_its_last_value_in_state_and_action(leader):
    leader.follower_state_cb(_msg(JOINT_NAMES, FOLLOWER))
    leader.leader_state_cb(_msg(JOINT_NAMES, ARM))
    leader.follower_state_cb(_partial(FOLLOWER + 0.05))
    leader.leader_state_cb(_partial(ARM + 0.05))
    frame = _record(leader)
    assert np.allclose(frame["state"][:6], _expected_hold(FOLLOWER, FOLLOWER + 0.05))
    assert np.allclose(frame["action"][:6], _expected_hold(ARM, ARM + 0.05))
    warnings = [text for text in leader.get_logger().warnings if "arm_elbow_flex" in text]
    assert any("/arm/joint_states" in text for text in warnings)
    assert any("/arm/leader_states" in text for text in warnings)


@pytest.mark.parametrize("callback", ["follower_state_cb", "leader_state_cb"])
def test_frames_are_skipped_until_every_joint_is_known(leader, callback):
    leader.follower_state_cb(_msg(JOINT_NAMES, FOLLOWER))
    leader.leader_state_cb(_msg(JOINT_NAMES, ARM))
    # Start over for one of the two arms, with a joint that has never arrived.
    setattr(leader, callback.replace("state_cb", "positions"), None)
    getattr(leader, callback)(_partial(FOLLOWER))
    assert _record(leader) is None
    assert any(
        "skip" in text.lower() and "arm_elbow_flex" in text
        for text in leader.get_logger().warnings
    )
    # The joint may arrive in a message of its own.
    getattr(leader, callback)(_msg(["arm_elbow_flex"], [FOLLOWER[MISSING]]))
    frame = _record(leader)
    key = "state" if callback == "follower_state_cb" else "action"
    assert np.allclose(frame[key][:6], FOLLOWER)


@pytest.mark.parametrize(
    "bad",
    [
        _msg(JOINT_NAMES, FOLLOWER[:3]),
        _msg(JOINT_NAMES, []),
        _msg(JOINT_NAMES, [0.1, 0.1, float("nan"), 0.1, 0.1, 0.1]),
        _msg([], [0.1, 0.1]),
        _msg(["wheel_left"], [3.0]),
    ],
    ids=["fewer-positions", "no-positions", "nan", "unnamed-short", "no-arm-joint"],
)
def test_malformed_message_keeps_the_last_pose(leader, bad):
    leader.follower_state_cb(_msg(JOINT_NAMES, FOLLOWER))
    leader.follower_state_cb(bad)
    assert np.allclose(_record(leader)["state"][:6], FOLLOWER)
    assert any("/arm/joint_states" in text for text in leader.get_logger().warnings)


def test_vr_command_holds_the_last_target_of_a_missing_joint(vr):
    _feed_robot(vr)
    _feed_teleop(vr)
    vr._vr_arm_cb(_partial(ARM + 0.05))
    frame = _record(vr)
    assert frame["arm_source"] == "teleop"
    assert np.allclose(frame["action"][:6], _expected_hold(ARM, ARM + 0.05))


def test_vr_mux_command_holds_the_last_target_of_a_missing_joint(vr):
    _feed_robot(vr)
    vr._vr_arm_mux_cb(_msg(JOINT_NAMES, ARM))
    vr._vr_arm_mux_cb(_partial(ARM + 0.05))
    frame = _record(vr)
    assert frame["arm_source"] == "mux"
    assert np.allclose(frame["action"][:6], _expected_hold(ARM, ARM + 0.05))


def test_vr_frames_are_skipped_until_the_whole_target_is_known(vr):
    _feed_robot(vr)
    vr._vr_arm_cb(_partial(ARM))
    assert _record(vr) is None
    vr._vr_arm_cb(_msg(JOINT_NAMES, ARM))
    assert np.allclose(_record(vr)["action"][:6], ARM)


def test_complete_messages_are_recorded_unchanged_without_a_warning(leader):
    before = len(leader.get_logger().warnings)
    leader.follower_state_cb(_msg(JOINT_NAMES, FOLLOWER))
    leader.leader_state_cb(_msg([name[4:] for name in JOINT_NAMES], ARM))
    frame = _record(leader)
    assert np.allclose(frame["state"][:6], FOLLOWER)
    assert np.allclose(frame["action"][:6], ARM)
    assert len(leader.get_logger().warnings) == before
