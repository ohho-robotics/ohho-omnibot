# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Many copies of the pick scene, stepped together on the CPU.

The policy starts from the home pose and gets a reward only. It never sees a
demonstration or a planned path.
"""

from __future__ import annotations

import os

import mujoco
import numpy as np
from mujoco import rollout

from omnibot_rl import pick_observation as pick
from rl_engine.mujoco_arm import scene

TICK = 2  # physics steps
TICKS = round(1.0 / pick.CONTROL_HZ / scene.TIMESTEP) // TICK
# arm_joint_trajectory_controller glides to each new command in 0.2 s, starting
# again from the measured pose. The gripper goes straight to its command.
# Without this the policy works here and fails in Gazebo.
GLIDE_STEPS = round(0.2 / scene.TIMESTEP)
GRIPPER_EXTRA_TICKS = 2
SETTLE_STEPS = 10
CUBE_X, CUBE_Y = pick.CUBE_AREA
BIN_X, BIN_Y = pick.PLACE_AREA
CUBE_YAW, BIN_YAW = 0.5, 0.3
DELAY_TICKS = (1, 8)  # 10 ms each, 4 fits Gazebo best
_SPEC = int(
    mujoco.mjtState.mjSTATE_CTRL
    | mujoco.mjtState.mjSTATE_MOCAP_POS
    | mujoco.mjtState.mjSTATE_MOCAP_QUAT
)


def yaw_of(quat) -> np.ndarray:
    w, x, y, z = quat.T
    return np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def in_bin(cube, bin_place, bin_yaw) -> np.ndarray:
    """Same limits as scripted_vr_pick.cube_in_bin, for a batch."""
    dx, dy = (cube - bin_place)[:, 0], (cube - bin_place)[:, 1]
    along = np.cos(bin_yaw) * dx + np.sin(bin_yaw) * dy
    across = -np.sin(bin_yaw) * dx + np.cos(bin_yaw) * dy
    height = cube[:, 2] - bin_place[:, 2]
    return (
        (np.abs(along) <= 0.062)
        & (np.abs(across) <= 0.052)
        & (height >= 0.015)
        & (height <= 0.07)
    )


class PickEnv:
    """``step`` resets finished copies and returns their first observation."""

    def __init__(self, count=1024, seed=0, plants=32, episode_s=15.0, randomize=True, threads=None):
        self.count = count
        self.rng = np.random.default_rng(seed)
        self.limit = int(episode_s * pick.CONTROL_HZ)
        self.randomize = randomize
        models = [scene.build(self._plant()) for _ in range(plants if randomize else 1)]
        self.models = [models[i % len(models)] for i in range(count)]
        # rollout wants its own copy per entry, but the same model may repeat.
        threads = threads or os.cpu_count() or 1
        self.data = [mujoco.MjData(models[0]) for _ in range(threads)]
        self.pool = rollout.Rollout(nthread=threads)
        model = models[0]
        self.size = mujoco.mj_stateSize(model, mujoco.mjtState.mjSTATE_FULLPHYSICS)
        cube = model.joint("cube").qposadr[0]
        first = model.joint(pick.JOINT_NAMES[0]).qposadr[0]
        self.cube_at, self.joint_at = 1 + cube, 1 + first
        self.state = np.zeros((count, self.size))
        zeros = lambda *shape: np.zeros((count, *shape))  # noqa: E731
        self.measured, self.previous = zeros(6), zeros(6)
        self.commands = zeros(3, 6)  # newest first
        self.action = zeros(6)
        self.bin_place, self.bin_yaw = zeros(3), zeros()
        # The set point: glide from here, to there, begun this many steps ago.
        self.glide_from, self.goal, self.glided = zeros(6), zeros(6), zeros()
        self.delay, self.age = zeros().astype(int), zeros().astype(int)
        self.settled = zeros().astype(int)
        self.cube_error = zeros(3)
        self.returns = zeros()
        self.best_lift = zeros()
        self.reset(np.ones(count, dtype=bool))

    def _plant(self) -> scene.Plant:
        if not self.randomize:
            return scene.Plant()
        draw = self.rng.uniform
        return scene.Plant(draw(0.85, 1.2), draw(0.9, 1.8), draw(0.03, 0.06), draw(0.97, 1.03))

    def reset(self, which, cube=None, cube_yaw=None, bin_place=None, bin_yaw=None) -> None:
        n = int(which.sum())
        if not n:
            return
        draw = self.rng.uniform
        if cube is None:
            cube = np.stack([draw(*CUBE_X, n), draw(*CUBE_Y, n)], axis=1)
            cube_yaw = draw(-CUBE_YAW, CUBE_YAW, n)
            bin_place = np.stack([draw(*BIN_X, n), draw(*BIN_Y, n)], axis=1)
            bin_yaw = np.pi / 2 + draw(-BIN_YAW, BIN_YAW, n)
        start = np.tile(pick.HOME, (n, 1))
        if self.randomize:
            start = start + draw(-0.04, 0.04, (n, 6))
        start = np.clip(start, pick.JOINT_LOW, pick.JOINT_HIGH)
        state = np.zeros((n, self.size))
        c, j = self.cube_at, self.joint_at
        state[:, c : c + 2], state[:, c + 2] = cube, scene.CUBE_REST_Z + 0.002
        state[:, c + 3], state[:, c + 6] = np.cos(cube_yaw / 2), np.sin(cube_yaw / 2)
        state[:, j : j + 6] = start
        self.state[which] = state
        self.measured[which] = self.previous[which] = start
        self.commands[which] = start[:, None, :]
        self.action[which] = 0.0
        self.bin_place[which] = np.column_stack([bin_place, np.full(n, scene.TABLE_TOP)])
        self.bin_yaw[which] = bin_yaw
        self.goal[which] = self.glide_from[which] = start
        self.glided[which] = GLIDE_STEPS
        low, high = DELAY_TICKS
        self.delay[which] = self.rng.integers(low, high + 1, n) if self.randomize else 4
        self.cube_error[which] = self.rng.normal(0, 0.0015, (n, 3)) if self.randomize else 0.0
        self.age[which] = self.settled[which] = 0
        self.returns[which] = self.best_lift[which] = 0.0

    @property
    def cube(self) -> np.ndarray:
        return self.state[:, self.cube_at : self.cube_at + 3]

    @property
    def cube_yaw(self) -> np.ndarray:
        return yaw_of(self.state[:, self.cube_at + 3 : self.cube_at + 7])

    def observe(self) -> np.ndarray:
        noise = self.rng.normal(0, 0.001, (self.count, 3)) if self.randomize else 0.0
        return pick.build(
            self.measured,
            self.previous,
            self.commands[:, 0],
            self.action,
            self.cube + self.cube_error + noise,
            self.cube_yaw,
            self.bin_place,
        )

    def _arrived(self, tick, delay, joints) -> np.ndarray:
        """Where a command reaches the joints in this tick, and which one."""
        slot = (delay - tick) // TICKS
        here = (delay - tick) % TICKS == 0
        rows = np.flatnonzero(here & (slot >= 0))
        goal = self.commands[rows, slot[rows]][:, joints]
        changed = (np.abs(goal - self.goal[rows][:, joints]) > 1e-4).any(axis=1)
        rows = rows[changed]
        self.goal[np.ix_(rows, joints)] = goal[changed]
        return rows

    def _physics(self) -> None:
        arm, gripper = np.arange(5), np.array([5])
        control = np.zeros((self.count, TICK, 13))
        control[:, :, 6:9] = self.bin_place[:, None]
        control[:, :, 9] = np.cos(self.bin_yaw / 2)[:, None]
        control[:, :, 12] = np.sin(self.bin_yaw / 2)[:, None]
        steps = np.arange(1, TICK + 1)[None, :]
        for tick in range(TICKS):
            now = self.state[:, self.joint_at : self.joint_at + 6]
            rows = self._arrived(tick, self.delay, arm)
            self.glide_from[rows] = now[rows]
            self.glided[rows] = 0
            self._arrived(tick, self.delay + GRIPPER_EXTRA_TICKS, gripper)
            part = np.minimum((self.glided[:, None] + steps) / GLIDE_STEPS, 1.0)
            way = (self.goal - self.glide_from)[:, None]
            control[:, :, :6] = self.glide_from[:, None] + way * part[:, :, None]
            control[:, :, 5] = self.goal[:, 5:6]
            states, _ = self.pool.rollout(
                self.models, self.data, self.state, control, control_spec=_SPEC, nstep=TICK
            )
            self.state = states[:, -1].copy()
            self.glided += TICK

    def step(self, action):
        action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
        command = pick.next_command(self.commands[:, 0], self.measured, action)
        self.commands = np.concatenate([command[:, None], self.commands[:, :2]], axis=1)
        self._physics()
        self.previous = self.measured
        self.measured = self.state[:, self.joint_at : self.joint_at + 6].copy()
        change = action - self.action
        self.action = action
        self.age += 1

        cube = self.cube
        inside = in_bin(cube, self.bin_place, self.bin_yaw)
        self.settled = np.where(inside, self.settled + 1, 0)
        reward, lift = self._reward(cube, inside, change)
        self.best_lift = np.maximum(self.best_lift, lift)
        success = self.settled >= SETTLE_STEPS
        broken = ~np.isfinite(self.state).all(axis=1)
        lost = (cube[:, 2] < scene.TABLE_TOP - 0.02) | broken
        reward = np.where(broken, 0.0, reward) + 60.0 * success - 2.0 * lost
        ended = success | lost
        out_of_time = (self.age >= self.limit) & ~ended
        self.returns += reward
        done = ended | out_of_time
        info = {
            "success": success,
            "lost": lost,
            "timeout": out_of_time,
            "returns": self.returns.copy(),
            "lifted": self.best_lift.copy() > 0.04,
        }
        # The value of a run cut short by the clock is taken from its last view.
        info["last"] = self.observe() if out_of_time.any() else None
        self.reset(done)
        return self.observe(), reward, ended, out_of_time, info

    def _reward(self, cube, inside, change):
        place, turn = pick.gripper_pose(self.measured)
        grasp = place + turn @ pick.GRASP_POINT
        gap = np.linalg.norm(cube - grasp, axis=1)
        reach = 0.4 * (1 - np.tanh(4 * gap)) + 0.6 * (1 - np.tanh(20 * gap))
        down = np.clip(turn[:, 2, 2], 0.0, 1.0)
        closing = np.arctan2(turn[:, 1, 0], turn[:, 0, 0])
        square = 0.5 + 0.5 * np.cos(4.0 * (closing - self.cube_yaw))
        height = cube[:, 2] - scene.CUBE_REST_Z
        lift = np.where(gap < 0.05, np.clip(height, 0.0, 0.11), 0.0)
        away = np.linalg.norm((cube - self.bin_place)[:, :2], axis=1)
        carry = np.clip(lift / 0.06, 0.0, 1.0) * (1 - np.tanh(5 * away))
        # Over the bin, opening the gripper is the next thing to learn.
        opening = np.clip((self.measured[:, 5] - 0.28) / 0.3, 0.0, 1.0)
        over = (away < 0.035) & (height > 0.02)
        waiting = 0.03 * reach * (0.5 + 0.25 * down + 0.25 * square) + 0.5 * lift + 0.12 * carry + 0.25 * over * opening
        # Holding the cube over the bin for good must be worth less than letting go.
        reward = np.where(inside, 0.6, waiting)
        return reward - 0.0005 * np.square(change).sum(axis=1), lift
