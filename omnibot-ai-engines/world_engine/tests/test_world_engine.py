# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The pick warning: its measure, its data checks and the exported model."""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

from world_engine import measure

torch = pytest.importorskip("torch")
sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "omnibot-ai-ros2/omnibot_lerobot"))


def test_limit_lets_few_good_picks_warn():
    worst = np.linspace(0.05, 0.95, 20)
    limit = measure.pick_limit(worst)
    assert sum(worst >= limit) == 2
    assert measure.pick_limit([0.3]) > 0.3
    assert measure.pick_limit([0.995]) > 0.995  # An upper cap would let it through.


def test_summary_counts_only_early_warnings_as_caught():
    tries = [
        {"success": False, "warned_at": 10.0},
        {"success": False, "warned_at": 40.0},
        {"success": True, "warned_at": None},
    ]
    found = measure.summary(tries)
    assert (found["caught_early"], found["caught_ever"], found["false_alarms"]) == (1, 2, 0)
    assert found["passed"]
    tries[2]["warned_at"] = 5.0
    assert not measure.summary(tries)["passed"]


def _run(folder, count=2, seconds=4.0):
    (folder / "tries").mkdir(parents=True)
    n = int(seconds / 0.2) + 1
    rng = np.random.default_rng(0)
    with open(folder / "progress.jsonl", "w", encoding="utf8") as log:
        for i in range(count):
            np.savez_compressed(
                folder / "tries" / f"try-{i + 1:03d}.npz",
                t=np.arange(n, dtype=np.float32) * 0.2,
                joints=rng.normal(size=(n, 6)).astype(np.float32),
                command=rng.normal(size=(n, 6)).astype(np.float32),
                images=rng.integers(0, 255, (n, 2, 128, 128, 3), dtype=np.uint8),
            )
            row = {
                "event": "trial_finished", "trial": i + 1, "seed": i, "success": i % 2 == 0,
                "outcome": "x", "duration_s": seconds, "inference_errors": 99 if i == 4 else 0,
            }
            log.write(json.dumps(row) + "\n")


def test_recordings_must_match_the_results(tmp_path):
    from world_engine.train import load_run

    _run(tmp_path / "broken", count=5)
    assert len(load_run(tmp_path / "broken")) == 4
    _run(tmp_path / "a")
    assert [one["success"] for one in load_run(tmp_path / "a")] == [True, False]
    (tmp_path / "a/tries/try-002.npz").unlink()
    with pytest.raises(ValueError, match="1 recordings for 2 results"):
        load_run(tmp_path / "a")


def test_robot_gets_the_same_risk_as_training(tmp_path):
    pytest.importorskip("torchvision")
    pytest.importorskip("onnx")
    pytest.importorskip("onnxruntime")
    from omnibot_lerobot.pick_warning import PickWarning
    from world_engine import train
    from world_engine.model import Eyes, Warner, export

    _run(tmp_path / "a", count=4)
    tries = train.load_run(tmp_path / "a")
    pictures = tries[0]["images"]
    eyes = Eyes(pretrained=False)
    train.see(eyes, tries, "cpu")
    scale = train.make_scale(tries, "cpu")
    inputs = train.inputs_of(scale, tries)
    models = [train.fit(inputs, [False, True] * 2, seed=s, epochs=1, judge_epochs=1, device="cpu") for s in (0, 1)]
    expected = train.risks(models, inputs[:1])[0]
    path = str(tmp_path / "warning.onnx")
    export(Warner(eyes, scale, models), path, limit=float(expected[3]), trained_on="test")

    robot = PickWarning(path)
    samples = [
        {"t": tries[0]["t"][i], "images": pictures[i], "joints": tries[0]["joints"][i].numpy(),
         "command": tries[0]["command"][i].numpy()}
        for i in range(len(pictures))
    ]
    got = [robot.step(sample) for sample in samples]
    assert np.allclose(got, expected, atol=1e-3)
    assert robot.warned_at is not None
    robot.reset()
    assert robot.warned_at is None
    assert robot.step(samples[0]) == pytest.approx(got[0], abs=1e-6)
