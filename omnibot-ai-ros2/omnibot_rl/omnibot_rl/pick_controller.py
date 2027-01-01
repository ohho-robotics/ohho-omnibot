# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Decides whether the pick policy may move the arm, and the next joint target.

No ROS imports. ``policy`` is a function from an observation (1, 50) to an
action (1, 6).
"""

from __future__ import annotations

import math

import numpy as np

from omnibot_rl import pick_observation as pick

FRESH_S = 0.5
AREA_MARGIN_M = 0.02
HEIGHT_MARGIN_M = 0.02


def _outside(place, area, height) -> bool:
    return any(
        not low - AREA_MARGIN_M <= value <= high + AREA_MARGIN_M
        for value, (low, high) in zip(place, area)
    ) or not abs(place[2] - height) <= HEIGHT_MARGIN_M


class PickController:
    def __init__(self, policy):
        self._policy = policy
        self._joints = (None, -math.inf)
        self._object = (None, -math.inf)
        self._place = (None, -math.inf)
        self.stop()

    def stop(self) -> None:
        """Forget the current try. The next one starts from the measured pose."""
        self._command = None

    def on_joints(self, names, positions, now) -> None:
        found = dict(zip(names, positions))
        values = [found.get(name) for name in pick.JOINT_NAMES]
        if all(value is not None and math.isfinite(value) for value in values):
            self._joints = (np.array(values, dtype=float), now)

    def on_object(self, place, yaw, now) -> None:
        if all(math.isfinite(value) for value in (*place, yaw)):
            self._object = ((np.array(place, dtype=float), float(yaw)), now)

    def on_place(self, place, now) -> None:
        if all(math.isfinite(value) for value in place):
            self._place = (np.array(place, dtype=float), now)

    def step(self, now):
        """(joint target, "") or (None, why the arm is not moved)."""
        values = []
        for (value, at), problem in (
            (self._joints, "no recent joint positions"),
            (self._object, "nothing tracks the object"),
            (self._place, "nothing says where to put the object"),
        ):
            if value is None or now - at > FRESH_S:
                self.stop()
                return None, problem
            values.append(value)
        joints, (thing, yaw), place = values
        if _outside(place, pick.PLACE_AREA, pick.TABLE_TOP):
            self.stop()
            return None, "the drop place is outside the area the policy was trained on"
        if self._command is None:
            if _outside(thing, pick.CUBE_AREA, pick.TABLE_TOP + 0.02):
                return None, "the object is outside the area the policy was trained on"
            self._command = np.clip(joints, pick.JOINT_LOW, pick.JOINT_HIGH)
            self._previous = joints
            self._action = np.zeros(pick.ACTION_DIM)
        view = pick.build(
            joints, self._previous, self._command, self._action, thing, yaw, place
        )
        action = np.asarray(self._policy(view), dtype=float).reshape(-1)
        if action.shape != (pick.ACTION_DIM,) or not np.isfinite(action).all():
            self.stop()
            return None, "the policy returned an unusable action"
        self._action = np.clip(action, -1.0, 1.0)
        self._command = pick.next_command(self._command, joints, self._action)
        self._previous = joints
        return self._command.copy(), ""
