"""The MuJoCo pick scene. Skipped where MuJoCo is not installed."""

import sys
from pathlib import Path

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")
ROOT = Path(__file__).resolve().parents[3]
sys.path[:0] = [
    str(ROOT / "omnibot-ai-engines"),
    str(ROOT / "omnibot-ai-ros2" / "omnibot_rl"),
    str(ROOT / "omnibot-ai-ros2" / "omnibot_lerobot"),
]

from omnibot_lerobot import scripted_vr_pick  # noqa: E402
from omnibot_rl import pick_observation as pick  # noqa: E402
from rl_engine.mujoco_arm import env as pick_env  # noqa: E402
from rl_engine.mujoco_arm import scene  # noqa: E402


def test_links_are_where_the_robot_model_puts_them():
    model = scene.build()
    data = mujoco.MjData(model)
    for joints in np.random.default_rng(1).uniform(pick.JOINT_LOW, pick.JOINT_HIGH, (10, 6)):
        for name, value in zip(pick.JOINT_NAMES, joints):
            data.joint(name).qpos[0] = value
        mujoco.mj_kinematics(model, data)
        place, turn = pick.gripper_pose(joints)
        assert np.allclose(data.body("link4").xpos, place[0], atol=1e-5)
        assert np.allclose(data.body("link4").xmat.reshape(3, 3), turn[0], atol=1e-5)


def test_the_scripted_pick_works_here_too():
    """The pick that succeeds in Gazebo must also succeed in the training scene."""
    env = pick_env.PickEnv(1, randomize=False, episode_s=60, threads=1)
    env.reset(
        np.array([True]),
        cube=np.array([[0.36, -0.15]]),
        cube_yaw=np.array([0.2]),
        bin_place=np.array([[0.357, 0.15]]),
        bin_yaw=np.array([np.pi / 2]),
    )
    phases = scripted_vr_pick.cube_phases(
        (0.36, -0.15, scene.CUBE_REST_Z, 0.2), (0.357, 0.15, scene.TABLE_TOP, np.pi / 2), (0, 0, 0, 0)
    )
    for phase in phases:
        goal = np.array(phase.joints)
        for tick in range(120):
            action = (goal - env.commands[0, 0]) / pick.MAX_STEP_RAD
            _, _, ended, _, info = env.step(action[None])
            if ended[0]:
                assert info["success"][0]
                return
            near = np.abs(env.measured[0, :5] - goal[:5]).max() < 0.03
            if near and tick >= 2 * phase.ticks:
                break
    # The arm is done, the cube may still be settling.
    for _ in range(20):
        _, _, ended, _, info = env.step(np.zeros((1, 6)))
        if ended[0]:
            assert info["success"][0]
            return
    pytest.fail("the scripted pick did not put the cube in the bin")


def test_holding_the_cube_over_the_bin_is_worth_less_than_letting_go():
    env = pick_env.PickEnv(1, randomize=False, threads=1)
    env.bin_place[0] = (*pick.grasp_point(env.measured)[0, :2], scene.TABLE_TOP)
    over = pick.grasp_point(env.measured)
    held, _ = env._reward(over, np.array([False]), np.zeros((1, 6)))
    dropped, _ = env._reward(over, np.array([True]), np.zeros((1, 6)))
    assert held[0] / (1 - 0.99) < 60 and dropped[0] > held[0]
