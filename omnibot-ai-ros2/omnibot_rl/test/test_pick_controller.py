"""The pick policy's inputs, its geometry, and when it may move the arm."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

HERE = Path(__file__).resolve()
sys.path[:0] = [str(HERE.parents[1]), str(HERE.parents[2] / "omnibot_lerobot")]

from omnibot_lerobot import so101_reach  # noqa: E402
from omnibot_rl import pick_observation as pick  # noqa: E402
from omnibot_rl.pick_controller import PickController  # noqa: E402

CUBE, PLACE = (0.36, -0.15, 0.189), (0.36, 0.15, 0.169)


def controller(action=(1, 0, 0, 0, 0, 0), joints=pick.HOME, cube=CUBE, place=PLACE):
    seen = []

    def policy(view):
        seen.append(view)
        return np.array([action], dtype=np.float32)

    found = PickController(policy)
    found.on_joints(pick.JOINT_NAMES, joints, 0.0)
    found.on_object(cube, 0.2, 0.0)
    found.on_place(place, 0.0)
    return found, seen


def test_geometry_matches_the_solver_used_for_the_demonstrations():
    joints = np.random.default_rng(0).uniform(pick.JOINT_LOW, pick.JOINT_HIGH, (40, 6))
    ours = pick.grasp_point(joints)
    for row, place in zip(joints, ours):
        assert np.allclose(place, so101_reach.grasp_point(row[:5]), atol=1e-9)


def test_observation_size_and_quarter_turn():
    q = np.array([pick.HOME])
    args = (q, q, q, np.zeros((1, 6)), [CUBE])
    one = pick.build(*args, [0.1], [PLACE])
    assert one.shape == (1, pick.OBSERVATION_DIM) and one.dtype == np.float32
    assert np.allclose(one, pick.build(*args, [0.1 + math.pi / 2], [PLACE]), atol=1e-5)


def test_a_step_is_small_and_stays_near_the_arm():
    found, seen = controller()
    target, problem = found.step(0.1)
    assert problem == "" and seen[0].shape == (1, pick.OBSERVATION_DIM)
    assert target[0] == pytest.approx(pick.MAX_STEP_RAD)
    # The arm does not follow: the target may not run away from it.
    for _ in range(50):
        target, _ = found.step(0.1)
    assert target[0] == pytest.approx(pick.MAX_LEAD_RAD)


def test_the_gripper_is_never_commanded_past_the_cube():
    found, _ = controller(action=(0, 0, 0, 0, 0, -9), joints=[0, 0, 0, 0, 0, 0.3])
    for _ in range(20):
        target, _ = found.step(0.1)
    assert target[5] == pytest.approx(pick.JOINT_LOW[5])


@pytest.mark.parametrize(
    "change, word",
    [
        ({"cube": (0.60, -0.15, 0.189)}, "object"),
        ({"cube": (0.36, -0.15, 0.40)}, "object"),
        ({"place": (0.36, -0.15, 0.169)}, "drop place"),
        ({"action": (math.nan, 0, 0, 0, 0, 0)}, "unusable"),
        ({"action": (0, 0, 0)}, "unusable"),
    ],
)
def test_refuses(change, word):
    target, problem = controller(**change)[0].step(0.1)
    assert target is None and word in problem


def test_old_or_missing_inputs_stop_the_arm():
    found, _ = controller()
    assert found.step(0.1)[0] is not None
    assert found.step(1.0) == (None, "no recent joint positions")
    found.on_joints(pick.JOINT_NAMES, pick.HOME, 1.0)
    assert found.step(1.1) == (None, "nothing tracks the object")
    found.on_object(CUBE, 0.0, 1.0)
    assert found.step(1.1) == (None, "nothing says where to put the object")
    # A pose with a hole in it is not used.
    found.on_place((math.nan, 0, 0), 1.0)
    assert found.step(1.1)[0] is None


def test_a_new_try_starts_from_the_measured_pose():
    found, _ = controller()
    for _ in range(5):
        found.step(0.1)
    found.stop()
    moved = pick.HOME + 0.2
    moved[5] = 0.5
    found.on_joints(pick.JOINT_NAMES, moved, 0.1)
    target, _ = found.step(0.1)
    assert target[0] == pytest.approx(0.2 + pick.MAX_STEP_RAD)


def test_the_cube_may_be_lifted_after_the_start():
    found, _ = controller()
    found.step(0.1)
    found.on_object((0.36, 0.0, 0.3), 0.0, 0.1)
    assert found.step(0.1)[1] == ""
