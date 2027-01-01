# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""What the pick warning sees: joints, the last command and small pictures.

The simulation recorder and the robot's warning node both use this file, so the
model runs on the same numbers it learned from. No ROS imports.
"""

from __future__ import annotations

import math
from typing import Any, Mapping, Sequence

import numpy as np

CAMERAS = ("observation.images.wrist", "observation.images.bev")
JOINTS = 6
SIDE = 128
STEP_S = 0.2
FRESH_S = 1.0


def small_image(bgr: Any) -> Any:
    """RGB uint8 SIDE x SIDE. The whole picture, with black bars to square it."""
    import cv2

    height, width = bgr.shape[:2]
    scale = SIDE / max(height, width)
    size = (max(1, round(width * scale)), max(1, round(height * scale)))
    shrunk = cv2.resize(bgr, size, interpolation=cv2.INTER_AREA)
    out = np.zeros((SIDE, SIDE, 3), np.uint8)
    top, left = (SIDE - size[1]) // 2, (SIDE - size[0]) // 2
    out[top : top + size[1], left : left + size[0]] = shrunk[:, :, ::-1]
    return out


class TrySampler:
    """One sample every STEP_S from the moment the policy is switched on."""

    def __init__(self) -> None:
        self._joints = (None, -math.inf)
        self._images: dict[str, tuple[Any, float]] = {}
        self._command = None
        self._started: float | None = None
        self._due = 0
        self._on = False

    @property
    def running(self) -> bool:
        return self._on

    def on_enable(self, enabled: bool) -> bool:
        """Returns True when a new try starts."""
        started = bool(enabled) and not self._on
        self._on = bool(enabled)
        if started or not self._on:
            self._started, self._due, self._command = None, 0, None
        return started

    def on_joints(self, positions: Sequence[float], now: float) -> None:
        values = np.array(list(positions)[:JOINTS], dtype=np.float32)
        if values.shape == (JOINTS,) and np.isfinite(values).all():
            self._joints = (values, now)

    def on_command(self, positions: Sequence[float]) -> None:
        values = np.array(list(positions)[:JOINTS], dtype=np.float32)
        if self._on and values.shape == (JOINTS,) and np.isfinite(values).all():
            self._command = values

    def on_image(self, camera: str, bgr: Any, now: float) -> None:
        """Keep the newest frame. It is only shrunk when a sample is due."""
        if camera in CAMERAS and bgr is not None:
            self._images[camera] = (bgr, now)

    def sample(self, now: float) -> Mapping[str, Any] | None:
        """The next sample when it is due and every input is recent, else None."""
        if not self._on:
            return None
        if self._started is None:
            self._started = now
        elapsed = now - self._started
        if elapsed + 1e-6 < self._due * STEP_S:
            return None
        joints, at = self._joints
        frames = [self._images.get(camera, (None, -math.inf)) for camera in CAMERAS]
        if joints is None or now - at > FRESH_S:
            return None
        if any(frame is None or now - seen > FRESH_S for frame, seen in frames):
            return None
        self._due = math.floor(elapsed / STEP_S + 1e-6) + 1
        command = joints if self._command is None else self._command
        return {
            "t": float(elapsed),
            "joints": joints.copy(),
            "command": command.copy(),
            "images": np.stack([small_image(frame) for frame, _ in frames]),
        }


class TryRecord:
    """Collects one try and saves it. The scorer's log holds the result."""

    def __init__(self) -> None:
        self._rows: list[Mapping[str, Any]] = []

    def add(self, row: Mapping[str, Any] | None) -> None:
        if row is not None:
            self._rows.append(row)

    def save(self, path: Any) -> int:
        """Write a compressed .npz. Returns the number of samples."""
        rows = self._rows
        if rows:
            np.savez_compressed(
                path,
                t=np.array([row["t"] for row in rows], np.float32),
                joints=np.stack([row["joints"] for row in rows]),
                command=np.stack([row["command"] for row in rows]),
                images=np.stack([row["images"] for row in rows]),
            )
        return len(rows)
