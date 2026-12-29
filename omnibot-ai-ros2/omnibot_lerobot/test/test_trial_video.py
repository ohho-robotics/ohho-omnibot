# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Trial videos: frame decoding, rate, and the finished file. No ROS."""

from __future__ import annotations

from pathlib import Path
import sys

import pytest

np = pytest.importorskip("numpy")
cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from omnibot_lerobot.trial_video import TrialVideo, to_bgr  # noqa: E402


def test_padded_rgb_becomes_bgr():
    row = bytes([1, 2, 3, 4, 5, 6, 0, 0])
    frame = to_bgr("rgb8", 2, 1, 8, row)
    assert frame.tolist() == [[[3, 2, 1], [6, 5, 4]]]
    assert to_bgr("rgb8", 2, 2, 8, row) is None
    assert to_bgr("mono8", 2, 1, 8, row) is None


def test_tiles_both_cameras_at_five_frames_a_second(tmp_path, monkeypatch):
    written = []

    class Writer:
        def __init__(self, path, *_args):
            Path(path).write_bytes(b"x")

        def isOpened(self):
            return True

        def write(self, frame):
            written.append(frame.shape)

        def release(self):
            pass

    monkeypatch.setattr(cv2, "VideoWriter", Writer)
    video = TrialVideo(tmp_path / "trial-001.mp4", ["wrist", "bev"])
    frame = np.zeros((48, 64, 3), np.uint8)
    video.add("wrist", frame, 0.0)
    assert not written
    for tick in range(20):
        video.add("bev", frame, tick * 0.05)
    assert written == [(240, 640, 3)] * 5
    assert video.close() == "trial-001.mp4"
    assert [p.name for p in tmp_path.iterdir()] == ["trial-001.mp4"]


def test_no_frames_means_no_video(tmp_path):
    assert TrialVideo(tmp_path / "trial-001.mp4", ["wrist"]).close() is None
