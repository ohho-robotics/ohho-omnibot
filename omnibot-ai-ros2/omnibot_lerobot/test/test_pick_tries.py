# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The fixed test tries and the tool that compares scores on them. No ROS."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys

import pytest

_PKG = Path(__file__).resolve().parents[1]
_REPO = _PKG.parents[1]
sys.path.insert(0, str(_PKG))

from omnibot_lerobot.pick_tries import (  # noqa: E402
    held_out_seeds,
    is_full_set,
    load_tries,
    moved_tries,
)

SEEDS = list(range(5000, 5050))


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


spawn = _load(
    "tries_spawn",
    _REPO / "omnibot-ros2/omnibot_bringup/scripts/pick_place_spawn.py",
)
compare = _load("compare_pick_scores", _REPO / "scripts/compare_pick_scores.py")


def test_stored_positions_match_the_scene_code():
    assert [row["seed"] for row in load_tries()["tries"]] == SEEDS
    assert moved_tries(spawn.layout_for_seed) == []
    # A change to the scene is noticed, and says which tries moved.
    assert moved_tries(lambda seed, layout: spawn.layout_for_seed(seed + 1, layout)) == SEEDS


def test_only_the_whole_test_counts_as_the_test():
    assert is_full_set(SEEDS, "low", 60.0)
    assert not is_full_set(SEEDS[:25], "low", 60.0)
    assert not is_full_set(SEEDS, "standard", 60.0)
    assert not is_full_set(SEEDS, "low", 45.0)


def test_recordings_may_not_use_test_tries():
    assert held_out_seeds(2000, 100) == []
    assert held_out_seeds(4990, 10) == []
    assert held_out_seeds(4990, 12) == [5000, 5001]


def _run(tmp_path, name, solved, **changes):
    run = {
        "run_status": "ran",
        "seeds": SEEDS,
        "trials": 50,
        "notes": "Scored. Scene layout: low.",
        "latency_ms": {"mean": 1, "p50": 2, "p95": 3},
        "guard_trips": {"stale_inference": 4},
        "inference_errors": 5,
        "trials_detail": [{"seed": s, "success": s in solved} for s in SEEDS],
        **changes,
    }
    folder = tmp_path / name
    folder.mkdir()
    (folder / "vla_gazebo_eval.json").write_text(json.dumps(run), encoding="utf-8")
    return str(folder)


def test_methods_are_compared_try_by_try(tmp_path):
    first = _run(tmp_path, "a", SEEDS[:26])
    second = _run(tmp_path, "b", SEEDS[10:40])
    text = compare.table({"ACT": compare.read_run(first), "BC": compare.read_run(second)})
    assert "| ACT | 26 of 50 | 39% to 65% |" in text
    assert "| BC | 30 of 50 | 46% to 72% | 14 / 10 | 0.54 | 2 / 3 | 4 | 5 |" in text


def test_other_tries_are_refused(tmp_path):
    for name, changes in (
        ("seeds", {"seeds": SEEDS[:25]}),
        ("scene", {"notes": "Scene layout: standard."}),
        ("unfinished", {"run_status": "not_run"}),
    ):
        with pytest.raises(SystemExit):
            compare.read_run(_run(tmp_path, name, [], **changes))


def test_luck_is_judged_on_the_tries_that_differ():
    assert compare.chance(0, 0) == 1.0
    assert compare.chance(3, 3) == 1.0
    assert compare.chance(0, 6) == pytest.approx(0.03125)
