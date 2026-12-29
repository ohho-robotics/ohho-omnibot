#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Forward and inverse kinematics for the SO-101 on the OmniBot base.

The joint origins are copied from omnibot.urdf.xacro, in base_footprint.
The arm has five joints, so a target is a point, a downward approach, and
the direction the fingers close along.
"""

from __future__ import annotations

import math

import numpy as np

_HALF_PI = math.pi / 2.0

# (xyz, rpy) from base_footprint to the shoulder pan joint: base_footprint_joint,
# arm_base_joint and the pan origin, with the two fixed offsets combined.
_PAN_ORIGIN = ((0.0938353, 0.0, 0.3044), (3.14159, 0.0, -3.14159))
_JOINT_ORIGINS = (
    ((-0.0303992, -0.0182778, -0.0542), (-1.5708, -1.5708, 0.0)),
    ((-0.11257, -0.028, 0.0), (0.0, 0.0, 1.5708)),
    ((-0.1349, 0.0052, 0.0), (0.0, 0.0, -1.5708)),
    ((0.0, -0.0611, 0.0181), (1.5708, 0.0486795, 3.14159)),
)
LIMITS = np.array(
    [
        (-1.91986, 1.91986),
        (-1.74533, 1.74533),
        (-1.69, 1.69),
        (-1.65806, 1.65806),
        (-2.74385, 2.84121),
    ]
)
# Centre of a 4 cm object held between the fingers, in arm_gripper_link.
GRASP_POINT = np.array([0.0095, 0.0, -0.080])

_SEEDS = (
    (0.0, 0.0, 0.0, 1.2, 0.0),
    (0.4, 0.5, 0.3, 0.9, 1.5),
    (-0.4, 0.5, 0.3, 0.9, -1.5),
    (0.0, -0.6, 0.9, 1.2, 0.0),
)


def _rotation(rpy) -> np.ndarray:
    roll, pitch, yaw = rpy
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def _transform(xyz, rpy) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = _rotation(rpy)
    matrix[:3, 3] = xyz
    return matrix


def _spin(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])


_FIXED = [_transform(*_PAN_ORIGIN)] + [_transform(*origin) for origin in _JOINT_ORIGINS]


def gripper_pose(joints) -> np.ndarray:
    """4x4 pose of arm_gripper_link in base_footprint."""
    matrix = np.eye(4)
    for fixed, angle in zip(_FIXED, joints):
        matrix = matrix @ fixed @ _spin(float(angle))
    return matrix


def grasp_point(joints) -> np.ndarray:
    matrix = gripper_pose(joints)
    return matrix[:3, :3] @ GRASP_POINT + matrix[:3, 3]


def _residual(joints, target, closing) -> np.ndarray:
    matrix = gripper_pose(joints)
    rotation = matrix[:3, :3]
    position = rotation @ GRASP_POINT + matrix[:3, 3] - target
    # The fingers point along the gripper's -Z. Keep that close to straight down.
    tilt = -rotation[:, 2] - np.array([0.0, 0.0, -1.0])
    parts = [position, 0.04 * tilt]
    if closing is not None:
        parts.append(0.02 * np.cross(rotation[:, 0], closing))
    return np.concatenate(parts)


def _descend(seed, target, closing) -> tuple[np.ndarray, float]:
    joints = np.clip(np.array(seed, dtype=float), LIMITS[:, 0], LIMITS[:, 1])
    error = _residual(joints, target, closing)
    damping = 1e-3
    for _ in range(60):
        jacobian = np.zeros((error.size, 5))
        for i in range(5):
            nudged = joints.copy()
            nudged[i] += 1e-6
            jacobian[:, i] = (_residual(nudged, target, closing) - error) / 1e-6
        step = np.linalg.solve(
            jacobian.T @ jacobian + damping * np.eye(5), -jacobian.T @ error
        )
        trial = np.clip(joints + step, LIMITS[:, 0], LIMITS[:, 1])
        trial_error = _residual(trial, target, closing)
        if np.linalg.norm(trial_error) < np.linalg.norm(error):
            joints, error, damping = trial, trial_error, damping * 0.5
        else:
            damping *= 4.0
        if damping > 1e3:
            break
    return joints, float(np.linalg.norm(error))


def solve(target, yaw=None, seed=None, tolerance: float = 0.008):
    """Joint angles that put the grasp point on ``target`` (base_footprint).

    ``yaw`` is the object's yaw in base_footprint. The fingers close across
    one of its two face pairs. ``seed`` keeps a path on one solution. Returns
    None when the point cannot be reached within ``tolerance`` metres.
    """
    target = np.asarray(target, dtype=float)
    if yaw is None:
        closings = [None]
    else:
        closings = [
            np.array([math.cos(yaw + k * _HALF_PI), math.sin(yaw + k * _HALF_PI), 0.0])
            for k in range(4)
        ]
    seeds = ([tuple(seed)] if seed is not None else []) + list(_SEEDS)
    best = None
    for start in seeds:
        for closing in closings:
            joints, cost = _descend(start, target, closing)
            miss = float(np.linalg.norm(grasp_point(joints) - target))
            if miss <= tolerance and (best is None or cost < best[1]):
                best = (joints, cost)
        # A seeded solution is used as soon as it works, to avoid flipping.
        if best is not None and seed is not None:
            break
    return None if best is None else tuple(float(value) for value in best[0])
