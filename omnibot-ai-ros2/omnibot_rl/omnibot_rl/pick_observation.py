# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""What the reinforcement-learning arm policy sees and how its action is used.

Training (rl_engine.mujoco_arm) and rl_arm_node both import this file, so the
robot cannot feed the policy something it was not trained on. NumPy only, no
ROS imports. Every function takes a leading batch dimension.

Positions are metres in base_footprint. Joint order is JOINT_NAMES.
"""

from __future__ import annotations

import numpy as np

JOINT_NAMES = (
    "arm_shoulder_pan",
    "arm_shoulder_lift",
    "arm_elbow_flex",
    "arm_wrist_flex",
    "arm_wrist_roll",
    "arm_gripper",
)
# The tighter of the URDF stops and the 1.57 rad command clip.
JOINT_LOW = np.array([-1.91, -1.55, -1.55, -1.55, -2.74, 0.25])
JOINT_HIGH = np.array([1.91, 1.55, 1.55, 1.55, 2.74, 0.78])
# The gripper stops at 0.25 rad. A 4 cm cube is held at about 0.28 rad, and in
# simulation a jaw commanded further pushes the cube through the other finger.

HOME = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 0.78])
CONTROL_HZ = 20.0
MAX_STEP_RAD = 0.05
# How far the command may run ahead of the measured joint.
MAX_LEAD_RAD = 0.4
ACTION_DIM = 6
OBSERVATION_DIM = 50

# Where training puts the cube and the bin: ((x low, high), (y low, high)).
# The low pick layout, a little wider.
CUBE_AREA = ((0.3075, 0.4075), (-0.23, -0.09))
PLACE_AREA = ((0.3325, 0.3825), (0.115, 0.185))
TABLE_TOP = 0.169  # 0.17 m in the simulated world, where the robot stands at z = 0.001.

# (xyz, rpy) of each joint in its parent. Copied from omnibot.urdf.xacro, as in
# omnibot_lerobot.so101_reach. The first is relative to base_footprint.
JOINT_ORIGINS = (
    ((0.0938353, 0.0, 0.3044), (3.14159, 0.0, -3.14159)),
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),
    ((-0.11257, -0.028, 0.0), (0.0, 0.0, 1.5708)),
    ((-0.1349, 0.0052, 0.0), (0.0, 0.0, -1.5708)),
    ((0.0, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),
)
# Midway between the open fingers, in arm_gripper_link.
GRASP_POINT = np.array([0.0215, 0.0, -0.080])


def rotation(rpy) -> np.ndarray:
    (cr, cp, cy), (sr, sp, sy) = np.cos(rpy), np.sin(rpy)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


_FIXED = [(np.array(xyz), rotation(np.array(rpy))) for xyz, rpy in JOINT_ORIGINS]


def gripper_pose(joints) -> tuple[np.ndarray, np.ndarray]:
    """Position (N, 3) and rotation (N, 3, 3) of arm_gripper_link."""
    joints = np.atleast_2d(np.asarray(joints, dtype=float))
    count = len(joints)
    place = np.zeros((count, 3))
    turn = np.broadcast_to(np.eye(3), (count, 3, 3))
    for i, (offset, fixed) in enumerate(_FIXED):
        place = place + turn @ offset
        c, s = np.cos(joints[:, i]), np.sin(joints[:, i])
        spin = np.zeros((count, 3, 3))
        spin[:, 0, 0], spin[:, 0, 1] = c, -s
        spin[:, 1, 0], spin[:, 1, 1] = s, c
        spin[:, 2, 2] = 1.0
        turn = turn @ fixed @ spin
    return place, turn


def grasp_point(joints) -> np.ndarray:
    place, turn = gripper_pose(joints)
    return place + turn @ GRASP_POINT


def next_command(command, measured, action) -> np.ndarray:
    """Joint target after one policy action in [-1, 1]."""
    action = np.clip(np.asarray(action, dtype=float), -1.0, 1.0)
    target = np.asarray(command, dtype=float) + MAX_STEP_RAD * action
    measured = np.asarray(measured, dtype=float)
    target = np.clip(target, measured - MAX_LEAD_RAD, measured + MAX_LEAD_RAD)
    return np.clip(target, JOINT_LOW, JOINT_HIGH)


def build(measured, previous, command, action, cube, cube_yaw, bin_place) -> np.ndarray:
    """Observation (N, OBSERVATION_DIM).

    ``measured`` and ``previous`` are joint positions now and one control step
    ago. ``command`` is the last joint target and ``action`` the last policy
    output. ``cube`` and ``bin_place`` are (N, 3), ``cube_yaw`` is (N,).
    """
    measured, previous, command, action, cube, bin_place = (
        np.atleast_2d(np.asarray(value, dtype=float))
        for value in (measured, previous, command, action, cube, bin_place)
    )
    yaw = np.atleast_1d(np.asarray(cube_yaw, dtype=float))
    place, turn = gripper_pose(measured)
    grasp = place + turn @ GRASP_POINT
    middle, half = (JOINT_HIGH + JOINT_LOW) / 2.0, (JOINT_HIGH - JOINT_LOW) / 2.0
    # A cube looks the same after a quarter turn.
    turned = np.stack([np.cos(4.0 * yaw), np.sin(4.0 * yaw)], axis=1)
    return np.concatenate(
        [
            (measured - middle) / half,
            np.clip((measured - previous) * CONTROL_HZ, -3.0, 3.0),
            (command - measured) / MAX_LEAD_RAD,
            10.0 * (grasp - np.array([0.35, 0.0, 0.25])),
            turn[:, :, 0],
            turn[:, :, 2],
            10.0 * (cube - np.array([0.35, 0.0, 0.25])),
            10.0 * (cube - grasp),
            turned,
            10.0 * (bin_place - np.array([0.35, 0.15, 0.17])),
            10.0 * (bin_place - cube),
            np.clip(action, -1.0, 1.0),
            (grasp[:, 2:3] - 0.17) * 10.0,
            np.linalg.norm(cube - grasp, axis=1, keepdims=True) * 10.0,
            np.linalg.norm((bin_place - cube)[:, :2], axis=1, keepdims=True) * 10.0,
        ],
        axis=1,
    ).astype(np.float32)
