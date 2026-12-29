# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Record one simulation trial as an H.264 MP4 that a browser can play."""

from __future__ import annotations

from pathlib import Path
from typing import Any

FPS = 5
TILE = (320, 240)


def to_bgr(encoding: str, width: int, height: int, step: int, data: bytes) -> Any:
    """Turn raw ``sensor_msgs/Image`` fields into a BGR array, or None."""
    import numpy as np

    if encoding not in ("rgb8", "bgr8") or step < width * 3:
        return None
    if len(data) < step * height or not width or not height:
        return None
    rows = np.frombuffer(data, np.uint8, step * height).reshape(height, step)
    image = rows[:, : width * 3].reshape(height, width, 3)
    return image if encoding == "bgr8" else image[:, :, ::-1]


class TrialVideo:
    """Tile the cameras side by side at a fixed rate of simulation time."""

    def __init__(self, path: Path, keys: list[str]) -> None:
        self.path = Path(path)
        self.keys = list(keys)
        self._partial = self.path.with_name(self.path.stem + ".partial.mp4")
        self._frames: dict[str, Any] = {}
        self._next: float | None = None
        self._writer: Any = None
        self.count = 0

    def add(self, key: str, frame: Any, now: float) -> None:
        """Keep the newest frame of ``key`` and write a tile when one is due."""
        import cv2
        import numpy as np

        if key not in self.keys or frame is None:
            return
        self._frames[key] = cv2.resize(frame, TILE)
        if len(self._frames) < len(self.keys):
            return
        if self._next is not None and now < self._next:
            return
        self._next = now + 1.0 / FPS
        if self._writer is None:
            self._partial.parent.mkdir(parents=True, exist_ok=True)
            self._writer = cv2.VideoWriter(
                str(self._partial),
                cv2.VideoWriter_fourcc(*"avc1"),
                FPS,
                (TILE[0] * len(self.keys), TILE[1]),
            )
            if not self._writer.isOpened():
                raise RuntimeError("OpenCV cannot write H.264 here")
        self._writer.write(np.hstack([self._frames[name] for name in self.keys]))
        self.count += 1

    def close(self) -> str | None:
        """Finish the file. Returns its name, or None when nothing was written."""
        if self._writer is None:
            return None
        self._writer.release()
        self._writer = None
        if not self.count:
            self._partial.unlink(missing_ok=True)
            return None
        self._partial.replace(self.path)
        return self.path.name
