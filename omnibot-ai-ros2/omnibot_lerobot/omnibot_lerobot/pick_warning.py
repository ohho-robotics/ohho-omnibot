# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Runs the exported world model and warns that a pick is about to fail.

It never moves the arm. The warning limit is stored in the model file, set from
runs that were not used for the test. No ROS imports.
"""

from __future__ import annotations

from typing import Any, Mapping

import numpy as np

from omnibot_lerobot.try_sampler import STEP_S

INPUTS = ("images", "joints", "command", "state")


class PickWarning:
    def __init__(self, path: str) -> None:
        import onnxruntime

        options = onnxruntime.SessionOptions()
        options.intra_op_num_threads = 2
        self._session = onnxruntime.InferenceSession(
            path, options, providers=["CPUExecutionProvider"]
        )
        found = {item.name: item for item in self._session.get_inputs()}
        if set(found) != set(INPUTS):
            raise ValueError(f"the model takes {sorted(found)}, expected {sorted(INPUTS)}")
        info = self._session.get_modelmeta().custom_metadata_map
        self.limit = float(info["limit"])
        if not 0.0 < self.limit < 1.0:
            raise ValueError(f"the warning limit {self.limit} is not between 0 and 1")
        if abs(float(info["step_s"]) - STEP_S) > 1e-9:
            raise ValueError(f"the model expects a sample every {info['step_s']} s")
        self.trained_on = info.get("trained_on", "")
        self._shape = [int(size) for size in found["state"].shape]
        self.reset()

    def reset(self) -> None:
        """Forget the last try."""
        self._state = np.zeros(self._shape, np.float32)
        self.warned_at: float | None = None
        self.risk: float | None = None

    def step(self, sample: Mapping[str, Any]) -> float:
        """Risk from 0 to 1. Once over the limit the warning stays for the try."""
        risk, state = self._session.run(
            ["risk", "next_state"],
            {
                "images": sample["images"][None].astype(np.uint8),
                "joints": sample["joints"][None].astype(np.float32),
                "command": sample["command"][None].astype(np.float32),
                "state": self._state,
            },
        )
        value = float(np.asarray(risk).reshape(-1)[0])
        if not np.isfinite(value) or not np.isfinite(state).all():
            raise ValueError("the model returned an unusable risk")
        self._state, self.risk = state, value
        if self.warned_at is None and value >= self.limit:
            self.warned_at = float(sample["t"])
        return value
