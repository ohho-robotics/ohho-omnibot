# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Base and arm with separate modes, and one person in control.

Runs the real gates of both muxes and the real control desk. No ROS 2 needed.
"""

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[3]
HYBRID_ROOT = REPO / "omnibot-ros2" / "omnibot_hybrid"
RL_ROOT = REPO / "omnibot-ai-ros2" / "omnibot_rl"
SRDF = REPO / "omnibot-ros2/omnibot_moveit_config/config/mecanum_bot.srdf"

sys.path.insert(0, str(HYBRID_ROOT))
sys.path.insert(0, str(RL_ROOT))

from omnibot_hybrid.control_desk import LEASE_S, ControlDesk  # noqa: E402
from omnibot_hybrid.control_grant import (  # noqa: E402
    ControlLock,
    grant_json,
    parse_grant,
)
from omnibot_hybrid.stream_gate import (  # noqa: E402
    ARM_REPORT_TIMEOUT_S,
    SLOW_MAX_ANGULAR,
    SLOW_MAX_LINEAR,
    StreamGate,
)
from omnibot_rl.arm_stream_gate import (  # noqa: E402
    ARM_CONTROL_MODES,
    CARRY_LEVEL_POSE,
    CARRY_POSE,
    ArmStreamGate,
)
from omnibot_rl.trajectory_player import (  # noqa: E402
    TrajectoryError,
    TrajectoryPlayer,
    keep_grip,
)

EXTENDED = dict.fromkeys(CARRY_POSE, 0.0)
SOURCES = ("teleop", "policy", "rl_arm", "moveit")


class Pair:
    """Both mux gates, joined by the arm report as on the robot."""

    def __init__(self, pose=None):
        self.now = 100.0
        self.base = StreamGate()
        self.arm = ArmStreamGate()
        self.pose = pose or CARRY_POSE
        self.step(0.0)

    def step(self, seconds=0.05, arm_source=None):
        self.now += seconds
        self.arm.note_joint_state(self.pose.keys(), self.pose.values(), self.now)
        if arm_source and self.arm.allows(arm_source):
            self.arm.note_forward(self.now)
        self.base.note_arm_report(self.arm.activity_json(self.now), self.now)
        return self.base.base_limit(self.now)

    def both(self, mode):
        assert self.base.set_mode(mode)
        assert self.arm.set_control_mode(mode)

    def arm_passes(self):
        return [source for source in SOURCES if self.arm.allows(source)]


# ── Separate modes ────────────────────────────────────────────────────────────


@pytest.mark.parametrize("arm_mode", ARM_CONTROL_MODES)
def test_arm_mode_does_not_touch_the_base(arm_mode):
    pair = Pair()
    assert pair.arm.set_own_mode(arm_mode)
    assert pair.arm_passes() == ([] if arm_mode == "hold" else [arm_mode])
    assert pair.base.mode == "teleop"
    assert pair.base.base_allows("teleop")


def test_base_mode_does_not_touch_the_arm():
    pair = Pair()
    pair.arm.set_own_mode("moveit")
    assert pair.base.set_base_mode("nav2")
    assert pair.arm_passes() == ["moveit"]
    assert pair.base.base_allows("nav2")
    assert not pair.base.base_allows("teleop")


def test_base_hold_passes_nothing():
    pair = Pair()
    assert pair.base.set_base_mode("hold")
    assert pair.base.take_base_stop() is True
    assert not any(map(pair.base.base_allows, ("teleop", "nav2", "vla", "rl_nav")))
    # Hold is a part mode. The old topic never accepted it.
    assert pair.base.set_mode("hold") is False


def test_old_control_mode_sets_both_and_ends_separate_modes():
    pair = Pair(EXTENDED)
    pair.base.set_base_mode("nav2")
    pair.arm.set_own_mode("moveit")
    assert pair.step(arm_source="moveit") == "locked"
    pair.both("vla")
    assert pair.arm_passes() == ["policy"]
    assert pair.step(arm_source="policy") == "free"


def test_moveit_is_reachable_only_by_the_arm_topic():
    gate = ArmStreamGate()
    assert gate.set_arm_mode("moveit") is False
    for mode in ("nav2", "vla", "rl_nav", "teleop"):
        gate.set_control_mode(mode)
        assert not gate.allows("moveit")


@pytest.mark.parametrize("raw", ["", "nope", None, 3])
def test_unknown_part_modes_are_ignored(raw):
    pair = Pair()
    assert pair.base.set_base_mode(raw) is False
    assert pair.arm.set_own_mode(raw) is False
    assert pair.step() == "free"


# ── How the arm limits the base ───────────────────────────────────────────────


def test_base_is_locked_while_the_arm_works_outside_carry():
    pair = Pair(EXTENDED)
    pair.arm.set_own_mode("moveit")
    assert pair.step() == "slow"  # Arm is still.
    assert pair.base.poll_lock(pair.now) is False
    assert pair.step(arm_source="moveit") == "locked"
    assert pair.base.poll_lock(pair.now) is True
    assert pair.base.poll_lock(pair.now) is False  # Zero once, not every cycle.
    assert pair.step(0.6) == "slow"


def test_base_moves_slowly_while_moveit_holds_the_carry_pose():
    pair = Pair()
    pair.arm.set_own_mode("moveit")
    assert pair.step(arm_source="moveit") == "slow"


def test_a_mode_message_that_reached_only_one_mux_still_limits_the_base():
    pair = Pair(EXTENDED)
    assert pair.base.set_mode("nav2")  # The arm mux missed it.
    assert pair.step() == "slow"
    assert pair.step(arm_source="teleop") == "locked"
    assert pair.arm.set_control_mode("nav2")
    assert pair.step(arm_source="policy") == "free"


def test_silent_arm_report_locks_the_base():
    pair = Pair()
    pair.arm.set_own_mode("moveit")
    assert pair.step() == "slow"
    assert pair.base.base_limit(pair.now + ARM_REPORT_TIMEOUT_S) == "locked"
    lone = StreamGate()
    lone.set_base_mode("nav2")
    assert lone.base_limit(0.0) == "locked"
    lone.set_mode("nav2")
    assert lone.base_limit(0.0) == "free"


def test_stale_or_unreadable_joints_are_not_carry():
    gate = ArmStreamGate()
    gate.note_joint_state(CARRY_POSE.keys(), CARRY_POSE.values(), 1.0)
    assert gate.in_carry(1.1) is True
    assert gate.in_carry(2.0) is False
    nan = dict(CARRY_POSE, arm_elbow_flex=float("nan"))
    gate.note_joint_state(nan.keys(), nan.values(), 2.0)
    assert gate.in_carry(2.0) is False
    short = {name[4:]: value for name, value in CARRY_POSE.items()}
    gate.note_joint_state(short.keys(), short.values(), 3.0)
    assert gate.in_carry(3.0) is True


def test_one_person_moving_both_by_hand_is_not_limited():
    pair = Pair(EXTENDED)
    pair.base.set_base_mode("teleop")
    pair.arm.set_own_mode("teleop")
    assert pair.step(arm_source="teleop") == "free"
    pair.base.set_base_mode("nav2")
    assert pair.step(arm_source="teleop") == "locked"


@pytest.mark.parametrize("raw", ["", "[]", "{}", '{"split": 1}', None])
def test_unreadable_arm_reports_change_nothing(raw):
    gate = StreamGate()
    gate.note_arm_report(raw, 0.0)
    assert gate.base_limit(0.0) == "free"


def test_slow_keeps_the_direction_and_both_ceilings():
    gate = StreamGate()
    vx, vy, wz = gate.slow(0.3, 0.4, 0.2)
    assert (vx**2 + vy**2) ** 0.5 == pytest.approx(SLOW_MAX_LINEAR)
    assert vx / vy == pytest.approx(0.75)
    assert wz == pytest.approx(0.2 * SLOW_MAX_LINEAR / 0.5)
    assert abs(gate.slow(0.0, 0.0, -2.0)[2]) == pytest.approx(SLOW_MAX_ANGULAR)
    assert gate.slow(0.05, 0.0, 0.1) == (0.05, 0.0, 0.1)


def test_a_level_gripper_is_a_carry_pose_too_and_halfway_is_not():
    gate = ArmStreamGate()
    gate.note_joint_state(CARRY_LEVEL_POSE.keys(), CARRY_LEVEL_POSE.values(), 1.0)
    assert gate.in_carry(1.1) is True
    middle = [(CARRY_POSE[n] + CARRY_LEVEL_POSE[n]) / 2 for n in CARRY_POSE]
    gate.note_joint_state(CARRY_POSE.keys(), middle, 1.2)
    assert gate.in_carry(1.3) is False


@pytest.mark.parametrize(
    ("name", "pose"), [("carry", CARRY_POSE), ("carry_level", CARRY_LEVEL_POSE)]
)
def test_carry_poses_match_the_moveit_named_poses(name, pose):
    body = re.search(
        rf'<group_state name="{name}" group="arm">(.*?)</group_state>',
        SRDF.read_text(encoding="utf-8"),
        re.DOTALL,
    ).group(1)
    found = re.findall(r'<joint name="([^"]+)" value="([^"]+)"', body)
    assert {name: float(value) for name, value in found} == pose


def test_stop_ends_separate_modes_and_refuses_new_ones():
    pair = Pair()
    pair.base.set_base_mode("nav2")
    pair.arm.set_own_mode("moveit")
    pair.base.set_emergency_stop(True)
    pair.arm.set_emergency_stop(True)
    assert pair.arm_passes() == []
    assert pair.base.set_base_mode("nav2") is False
    assert pair.arm.set_own_mode("moveit") is False
    assert pair.arm.active_mode == "teleop"
    for gate in (pair.base, pair.arm):
        gate.set_emergency_stop(False)
        gate.note_safety_state('{"latched": true, "reason": "estop"}')
        gate.note_safety_state('{"latched": false, "reason": ""}')
    assert pair.arm_passes() == ["teleop"]
    assert pair.base.mode == "teleop"


# ── One person in control ─────────────────────────────────────────────────────


def _ask(desk, action, client, now=0.0, **extra):
    return desk.request(json.dumps({"action": action, "client": client, **extra}), now)


def _send(desk, seq, now=0.0, client="a", ticket=None, **fields):
    ticket = desk.ticket if ticket is None else ticket
    body = {"client": client, "ticket": ticket, "seq": seq, **fields}
    return desk.command(json.dumps(body), now)


@pytest.fixture()
def desk():
    desk = ControlDesk(first_ticket=1000.7)
    assert _ask(desk, "claim", "a", name="Phone").ok
    return desk


def test_only_one_person_can_claim(desk):
    assert not _ask(desk, "claim", "b").ok
    assert desk.client == "a"
    assert not _send(desk, 1, client="b").ok
    assert not _ask(desk, "release", "b").ok
    assert json.loads(desk.state_json()) == {
        "held": True, "client": "a", "name": "Phone", "ticket": 1000, "lease_s": 10.0,
    }


def test_take_over_makes_the_old_ticket_useless(desk):
    old = desk.ticket
    assert _send(desk, 1).ok
    assert _ask(desk, "take", "b").changed
    assert _send(desk, 2, ticket=old).reason == "not_in_control"
    assert _ask(desk, "take", "a").changed
    assert _send(desk, 3, ticket=old).reason == "old_ticket"
    assert _send(desk, 0).ok


def test_late_and_repeated_commands_are_ignored(desk):
    assert _send(desk, 5).ok
    assert _send(desk, 5).reason == "old_sequence"
    assert _send(desk, 4).reason == "old_sequence"
    assert _send(desk, True).reason == "old_sequence"
    assert _send(desk, 6).ok


def test_silence_frees_control_but_commands_keep_it(desk):
    assert desk.tick(LEASE_S - 0.1) is False
    assert _send(desk, 1, now=LEASE_S - 0.1).ok
    assert desk.tick(LEASE_S + 1.0) is False
    assert desk.tick(2 * LEASE_S) is True
    assert desk.held is False
    assert desk.tick(3 * LEASE_S) is False


@pytest.mark.parametrize(
    "fields",
    [
        {"twist": [0.1, 0.0]},
        {"twist": [0.1, 0.0, float("nan")]},
        {"twist": "fast"},
        {"twist": [True, 0, 0]},
        {"joints": {}},
        {"joints": {"arm_gripper": "open"}},
        {"mode": 3},
        {"arm": ""},
        {"mission": "x" * 20001},
    ],
)
def test_a_bad_field_rejects_the_whole_command(desk, fields):
    reply = _send(desk, 1, base="nav2", **fields)
    assert not reply.ok
    assert reply.modes == {}


@pytest.mark.parametrize("raw", ["", "[]", "{}", '{"action": "claim"}', None])
def test_unreadable_requests_are_refused(raw):
    desk = ControlDesk(1)
    assert not desk.request(raw, 0.0).ok
    assert not desk.command(raw, 0.0).ok
    assert desk.held is False


def test_new_holder_does_not_inherit_a_pushed_stick(desk):
    push, rest = (0.2, 0.0, 0.0), (0.0, 0.0, 0.0)
    assert desk.admit_twist(push, 1.0)
    _ask(desk, "take", "b", now=1.05)
    assert not desk.admit_twist(push, 1.10)
    assert not desk.admit_twist(push, 1.15)
    assert desk.admit_twist(rest, 1.20)
    assert desk.admit_twist(push, 1.25)
    # An ignored stream is still a pushed stick after control is released.
    desk.note_twist(1.9)
    _ask(desk, "release", "b", now=1.95)
    assert not desk.admit_twist(push, 2.0)
    assert desk.admit_twist(push, 2.5)


def test_control_lock_and_grants():
    lock = ControlLock()
    lock.on_state("not json")
    lock.on_state('{"held": "yes"}')
    assert lock.held is False
    lock.on_state('{"held": true}')
    assert lock.held is True
    assert parse_grant(grant_json(both="nav2", mission="navigate:kitchen")) == {
        "both": "nav2", "mission": "navigate:kitchen",
    }
    assert parse_grant('{"both": 3, "other": "x"}') == {}


# ── MoveIt trajectories ───────────────────────────────────────────────────────


def test_player_follows_points_and_holds_both_ends():
    player = TrajectoryPlayer(["j"], [(0.0, [0.0], []), (2.0, [1.0], [])])
    assert [player.sample(t)["j"] for t in (-1, 0, 1, 2, 9)] == [0, 0, 0.5, 1, 1]
    assert player.goal_error({"j": 0.9}) == pytest.approx(0.1)
    assert player.start_error({"j": -0.2}) == pytest.approx(0.2)


def test_player_matches_velocities_at_the_points():
    player = TrajectoryPlayer(["j"], [(0.0, [0.0], [0.0]), (1.0, [1.0], [0.0])])
    assert player.sample(0.5)["j"] == pytest.approx(0.5)
    assert player.sample(0.01)["j"] < 0.001
    assert player.sample(0.99)["j"] > 0.999


@pytest.mark.parametrize(
    "names,points",
    [
        ([], [(0.0, [], [])]),
        (["a", "a"], [(0.0, [0, 0], [])]),
        (["a"], []),
        (["a"], [(0.0, [0, 1], [])]),
        (["a"], [(0.0, [float("nan")], [])]),
        (["a"], [(1.0, [0], []), (1.0, [1], [])]),
        (["a"], [(-1.0, [0], [])]),
    ],
)
def test_player_refuses_unsafe_trajectories(names, points):
    with pytest.raises(TrajectoryError):
        TrajectoryPlayer(names, points)


def test_a_new_arm_goal_does_not_loosen_the_grip():
    # Told to close to -0.1 rad, stopped at 0.15 rad by an object.
    assert keep_grip(-0.1, 0.15) == pytest.approx(0.05)
    # Not held up by anything: the target stays what it was.
    assert keep_grip(0.8, 0.79) == pytest.approx(0.8)


def test_xbox_mode_drives_the_base_and_leaves_the_arm_in_teleop():
    pair = Pair()
    assert pair.base.set_mode("xbox")
    assert pair.arm.set_control_mode("xbox")
    pair.step()
    assert pair.base.base_allows("xbox")
    assert not any(map(pair.base.base_allows, ("teleop", "nav2", "vla", "rl_nav")))
    assert pair.arm.active_mode == "teleop"
    # Both are moved by hand, so the arm does not limit the base.
    assert pair.base.base_limit(pair.now) == "free"

    pair.base.set_emergency_stop(True)
    assert pair.base.mode == "teleop"
    assert not pair.base.set_mode("xbox")


def test_every_mode_but_xbox_ignores_the_controller():
    base = StreamGate()
    for mode in ("teleop", "nav2", "vla", "rl_nav"):
        base.set_mode(mode)
        assert not base.base_allows("xbox")
