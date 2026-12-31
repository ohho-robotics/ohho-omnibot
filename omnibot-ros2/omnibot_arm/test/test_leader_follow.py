"""When the leader arm may command the follower. No ROS and no hardware."""

import ast
import os
import sys

import pytest
import yaml

_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, os.path.join(_ROOT, "scripts"))

import leader_follow  # noqa: E402
from arm_safety import MAX_JOINT_DELTA_RAD  # noqa: E402
from servo_offsets import JOINT_NAMES  # noqa: E402

NAMES = list(JOINT_NAMES)
POSE = [0.5, -0.4, 0.3, 0.2, -0.1, 0.4]
ARMED = '{"armed": true, "latched": false, "reason": ""}'
LATCHED = '{"armed": false, "latched": true, "reason": "estop"}'


class Rig:
    """Feeds both arms at 100 Hz and collects what would be published."""

    def __init__(self, **kwargs):
        self.follow = leader_follow.LeaderFollow(NAMES, **kwargs)
        self.now = 100.0
        self.leader = list(POSE)
        self.follower = list(POSE)
        self.follow.on_safety_state(ARMED)

    def run(self, seconds, leader=True, follower=True):
        sent = []
        for _ in range(round(seconds * 100)):
            self.now += 0.01
            if follower:
                self.follow.on_follower(NAMES, self.follower, self.now)
            if leader:
                command = self.follow.on_leader(NAMES, self.leader, self.now)
                if command is not None:
                    sent.append(command)
            self.follow.tick(self.now)
        return sent

    def start(self):
        assert self.run(1.5), self.follow.reason
        return self


class TestStart:
    def test_follows_after_the_poses_match_for_a_second(self):
        rig = Rig()
        assert rig.run(0.9) == []
        assert rig.run(0.3)[-1] == pytest.approx(POSE)
        assert rig.follow.following

    @pytest.mark.parametrize("joint", range(6))
    def test_any_joint_out_of_place_blocks_the_start(self, joint):
        rig = Rig()
        rig.leader[joint] += 0.12
        assert rig.run(5.0) == []
        assert NAMES[joint] in rig.follow.reason

    def test_passing_through_the_pose_does_not_start(self):
        rig = Rig()
        assert rig.run(0.5) == []
        rig.leader[0] += 0.3
        assert rig.run(0.5) == []
        rig.leader[0] -= 0.3
        assert rig.run(0.9) == []

    def test_tolerance_cannot_exceed_one_driver_step(self):
        rig = Rig(start_tolerance_rad=2.0)
        assert rig.follow.start_tolerance_rad == MAX_JOINT_DELTA_RAD

    def test_bad_tolerance_is_refused(self):
        for value in (0.0, -1.0, float("nan")):
            with pytest.raises(ValueError):
                Rig(start_tolerance_rad=value)

    def test_needs_the_safety_gate(self):
        rig = Rig()
        rig.follow.on_safety_state(LATCHED)
        assert rig.run(3.0) == []
        rig.follow.on_safety_state("not json")
        assert rig.run(3.0) == []

    def test_needs_a_follower_pose(self):
        assert Rig().run(3.0, follower=False) == []

    def test_incomplete_or_non_finite_leader_is_ignored(self):
        rig = Rig()
        rig.run(0.1)
        for names, pose in (
            (NAMES[:5], POSE[:5]),
            (NAMES, POSE[:5]),
            (NAMES, [float("nan")] + POSE[1:]),
        ):
            assert rig.follow.on_leader(names, pose, rig.now) is None


class TestStop:
    """Every stop needs the poses to match again before motion resumes."""

    def _assert_stopped_until_rematched(self, rig):
        assert not rig.follow.following
        rig.leader[0] += 0.3
        assert rig.run(3.0) == []
        rig.leader[0] -= 0.3
        assert rig.run(0.9) == []
        assert rig.run(0.3)

    def test_gate_disarmed(self):
        rig = Rig().start()
        rig.follow.on_safety_state(LATCHED)
        assert rig.run(0.05) == []
        rig.follow.on_safety_state(ARMED)
        self._assert_stopped_until_rematched(rig)

    def test_emergency_stop_needs_arm_enable(self):
        rig = Rig().start()
        rig.follow.on_emergency_stop(True)
        rig.follow.on_arm_enable(True)  # ignored during the stop, like the driver
        rig.follow.on_emergency_stop(False)
        assert rig.run(3.0) == []
        assert "/arm/enable" in rig.follow.reason
        rig.follow.on_arm_enable(True)
        self._assert_stopped_until_rematched(rig)

    def test_torque_off(self):
        rig = Rig().start()
        rig.follow.on_arm_enable(False)
        assert rig.run(3.0) == []

    @pytest.mark.parametrize("mode", ["vla", "nav2", "rl_nav"])
    def test_other_control_mode(self, mode):
        rig = Rig().start()
        rig.follow.on_control_mode(mode)
        assert rig.run(3.0) == []
        rig.follow.on_control_mode("teleop")
        self._assert_stopped_until_rematched(rig)

    def test_unknown_control_mode_is_ignored_like_the_mux(self):
        rig = Rig().start()
        rig.follow.on_control_mode("nonsense")
        assert rig.run(0.05)

    def test_emergency_stop_returns_to_teleop_like_the_mux(self):
        rig = Rig().start()
        rig.follow.on_control_mode("vla")
        rig.follow.on_emergency_stop(True)
        rig.follow.on_safety_state(LATCHED)
        rig.follow.on_control_mode("vla")
        rig.follow.on_emergency_stop(False)
        rig.follow.on_safety_state(ARMED)
        assert rig.run(2.0) == []
        rig.follow.on_arm_enable(True)
        self._assert_stopped_until_rematched(rig)

    @pytest.mark.parametrize("quiet", ["leader", "follower"])
    def test_silent_arm(self, quiet):
        rig = Rig().start()
        rig.run(0.3, **{quiet: False})
        self._assert_stopped_until_rematched(rig)

    def test_follower_that_does_not_follow(self):
        rig = Rig().start()
        rig.leader[1] += 0.6
        assert rig.run(0.05) == []
        assert "arm_shoulder_lift" in rig.follow.reason

    def test_gripper_may_lag_because_it_holds_an_object(self):
        rig = Rig().start()
        rig.leader[5] = -0.4
        assert rig.run(0.5)
        assert rig.follow.following


def test_commands_are_no_faster_than_20_hz():
    """The 0.15 rad limit is per message, so the rate sets the top speed."""
    rig = Rig().start()
    assert 18 <= len(rig.run(1.0)) <= 20


def test_off_by_default():
    with open(os.path.join(_ROOT, "config", "arm_params.yaml"), encoding="utf-8") as f:
        params = yaml.safe_load(f)
    assert params["arm_driver_node"]["ros__parameters"]["teleop_mode"] is False
    leader = params["leader_teleop_node"]["ros__parameters"]
    assert leader["enabled"] is False
    assert leader["publish_heartbeat"] is False


@pytest.mark.parametrize(
    "launch",
    [
        os.path.join(_ROOT, "launch", "arm.launch.py"),
        os.path.join(
            _ROOT, "..", "omnibot_bringup", "launch", "mobile_manipulation.launch.py"
        ),
    ],
)
def test_launch_arguments_are_off_by_default(launch):
    with open(launch, encoding="utf-8") as handle:
        tree = ast.parse(handle.read())
    defaults = {
        call.args[0].value: {k.arg: k.value for k in call.keywords}["default_value"]
        for call in ast.walk(tree)
        if isinstance(call, ast.Call)
        and getattr(call.func, "id", "") == "DeclareLaunchArgument"
    }
    for name in ("leader_follow", "leader_heartbeat"):
        assert defaults[name].value == "false"


def test_only_publishes_into_the_teleop_safety_path():
    path = os.path.join(_ROOT, "scripts", "leader_teleop_node.py")
    with open(path, encoding="utf-8") as handle:
        text = handle.read()
    assert text.count("create_publisher(") == 2
    assert 'COMMAND_TOPIC = "/arm/joint_commands/teleop_raw"' in text
    assert "JointState, COMMAND_TOPIC" in text
    assert 'Empty, "/ohho/heartbeat"' in text
