# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The samples the pick warning learns from and runs on."""

import numpy as np

from omnibot_lerobot.try_sampler import CAMERAS, SIDE, TryRecord, TrySampler, small_image


def _feed(sampler, now, value=0.0):
    sampler.on_joints([value] * 6, now)
    for camera in CAMERAS:
        sampler.on_image(camera, np.full((240, 320, 3), (10, 20, 30), np.uint8), now)


def test_small_image_is_square_rgb_with_black_bars():
    image = small_image(np.full((240, 320, 3), (10, 20, 30), np.uint8))
    assert image.shape == (SIDE, SIDE, 3)
    assert image[SIDE // 2, SIDE // 2].tolist() == [30, 20, 10]
    assert not image[0].any()


def test_samples_only_while_the_policy_is_on_and_at_a_steady_rate():
    sampler = TrySampler()
    _feed(sampler, 0.0)
    assert sampler.sample(0.0) is None
    assert sampler.on_enable(True) and not sampler.on_enable(True)
    times = []
    for tick in range(101):
        now = 5.0 + tick * 0.01
        _feed(sampler, now)
        row = sampler.sample(now)
        if row:
            times.append(row["t"])
    assert np.allclose(times, [0.0, 0.2, 0.4, 0.6, 0.8, 1.0], atol=0.011)


def test_stale_inputs_give_no_sample():
    sampler = TrySampler()
    sampler.on_enable(True)
    _feed(sampler, 0.0)
    assert sampler.sample(0.0) is not None
    assert sampler.sample(3.0) is None


def test_a_new_try_forgets_the_last_command():
    sampler = TrySampler()
    sampler.on_enable(True)
    _feed(sampler, 0.0)
    sampler.on_command([1.0] * 6)
    assert sampler.sample(0.0)["command"].tolist() == [1.0] * 6
    sampler.on_enable(False)
    sampler.on_command([2.0] * 6)
    sampler.on_enable(True)
    assert sampler.sample(0.1)["command"].tolist() == [0.0] * 6


def test_record_saves_the_samples(tmp_path):
    sampler, record = TrySampler(), TryRecord()
    sampler.on_enable(True)
    _feed(sampler, 0.0)
    record.add(sampler.sample(0.0))
    record.add(None)
    path = tmp_path / "try-001.npz"
    assert record.save(path) == 1
    saved = np.load(path)
    assert saved["images"].shape == (1, 2, SIDE, SIDE, 3)
    assert saved["joints"].shape == saved["command"].shape == (1, 6)
