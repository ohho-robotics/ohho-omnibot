# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Eval-log schema, latency stats, and the cube-in-bin scorer. No ROS."""

from __future__ import annotations

import importlib.util
from pathlib import Path
import sys

import pytest

_PKG_DIR = Path(__file__).resolve().parents[1]
_REPO = _PKG_DIR.parents[1]
if str(_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_PKG_DIR))

from omnibot_lerobot.vla_gazebo_eval import (  # noqa: E402
    cube_in_bin,
    git_sha,
    latency_stats,
    make_eval_document,
    make_trial_row,
    percentile_policy,
    render_markdown,
    seeds_from_start,
    validate_eval_log,
    write_eval_logs,
)


def _pick_place():
    path = _REPO / "scripts" / "eval_pick_place.py"
    spec = importlib.util.spec_from_file_location("ohh446_eval_pick_place_test", path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(spec.name, None)
        raise
    return module


def _row(**overrides):
    payload = dict(
        trial=1,
        seed=446,
        success=False,
        outcome="timeout",
        duration_s=1.0,
        black_frame=0,
        stale_inference=0,
        samples_ms=[10.0, 20.0, 30.0, 40.0, 100.0],
        detail="timeout before the cube was in the bin",
    )
    payload.update(overrides)
    return make_trial_row(**payload)


def _ran(**overrides):
    row = overrides.pop("row", _row())
    payload = dict(
        task="pick up the cube and place it in the bin",
        model_type="smolvla",
        checkpoint="lerobot/smolvla_base",
        device="cuda",
        gpu_name="NVIDIA GeForce RTX 5060 Ti",
        torch_version="0.0.0",
        lerobot_version="0.0.0",
        world="apartment",
        seeds=[446],
        run_status="ran",
        notes="Measured in Gazebo.",
        trials_detail=[row],
        samples_ms=[10.0, 20.0, 30.0, 40.0, 100.0],
        latency_source="/policy/inference_ms",
        black_frame=1,
        stale_inference=2,
        guard_active=True,
        final_control_mode="teleop",
        final_policy_enabled=False,
        git_sha_value="abc",
        timestamp_utc="2026-11-30T00:00:00Z",
    )
    payload.update(overrides)
    return make_eval_document(**payload)


def test_git_sha_uses_hex_override(monkeypatch):
    monkeypatch.setenv("OMNIBOT_GIT_SHA", "AbC1234")
    assert git_sha() == "abc1234"
    monkeypatch.setenv("OMNIBOT_GIT_SHA", "not-a-sha")
    assert git_sha() != "not-a-sha"


def test_default_seeds_are_446_through_455():
    assert seeds_from_start(446, 10) == list(range(446, 456))


def test_latency_stats_match_policy_node_index():
    samples = [10.0, 30.0, 20.0, 100.0, 40.0]
    ordered = sorted(samples)
    assert percentile_policy(ordered, 0.50) == 20.0
    assert percentile_policy(ordered, 0.95) == 40.0
    stats = latency_stats(samples)
    assert stats["mean"] == pytest.approx(40.0)
    assert stats["p50"] == pytest.approx(20.0)
    assert stats["p95"] == pytest.approx(40.0)
    assert latency_stats([]) is None
    single = latency_stats([5.0])
    assert single == {"mean": 5.0, "p50": 5.0, "p95": 5.0}


def test_cube_in_bin_matches_existing_rule():
    api = _pick_place()
    bin_pose = (0.40, 1.10, 0.73)
    inside = (0.40, 1.10, 0.77)
    outside = (0.0, 0.0, 0.2)
    assert cube_in_bin(inside, bin_pose) is True
    assert cube_in_bin(outside, bin_pose) is False
    assert cube_in_bin(inside, bin_pose) is api.cube_in_bin(inside, bin_pose)
    assert cube_in_bin(outside, bin_pose) is api.cube_in_bin(outside, bin_pose)
    layout = api.layout_for_seed(446)
    spawned = (layout.cube.x, layout.cube.y, layout.cube.z)
    bin_xyz = (layout.bin.x, layout.bin.y, layout.bin.z)
    assert cube_in_bin(spawned, bin_xyz) is api.cube_in_bin(spawned, bin_xyz)
    assert cube_in_bin(spawned, bin_xyz) is False


def test_ran_log_validates_and_does_not_claim_zero_success():
    document = _ran()
    assert validate_eval_log(document) == []
    assert document["sim_only"] is True
    assert document["issue"] == "OHH-446"
    assert document["successes"] == 0
    assert document["success_rate"] == 0.0
    assert document["claims_task_success"] is False
    assert document["device"] == "cuda (NVIDIA GeForce RTX 5060 Ti)"
    assert document["latency_ms"]["p50"] == 20.0
    assert document["guard_trips"]["total"] == 3
    text = render_markdown(document)
    assert "OHH-446" in text
    assert "not measured" not in text.split("Success rate")[1].split("\n")[0]


def test_success_claim_requires_a_positive_measured_rate():
    row = _row(success=True, outcome="success", detail="cube in bin")
    document = _ran(row=row, seeds=[446])
    assert document["successes"] == 1
    assert document["success_rate"] == 1.0
    assert document["claims_task_success"] is True
    assert validate_eval_log(document) == []


def test_plumbing_log_never_claims_task_success():
    row = _row(success=True, outcome="success", detail="cube in bin")
    document = _ran(
        model_type="reference_linear",
        checkpoint="reference_linear",
        device="cpu",
        gpu_name=None,
        row=row,
        plumbing=True,
    )
    assert document["plumbing"] is True
    assert document["claims_task_success"] is False
    assert document["successes"] == 1
    assert "does not claim" in document["notes"]
    assert validate_eval_log(document) == []


def test_not_run_log_has_no_invented_numbers():
    document = make_eval_document(
        task="pick up the cube and place it in the bin",
        model_type="openvla",
        checkpoint="openvla/openvla-7b",
        device="cuda",
        gpu_name="should-not-stick",
        torch_version=None,
        lerobot_version=None,
        world="apartment",
        seeds=list(range(446, 456)),
        run_status="not_run",
        notes="",
        not_run_reason="CUDA out of memory",
        git_sha_value="abc",
        timestamp_utc="2026-11-30T00:00:00Z",
    )
    assert validate_eval_log(document) == []
    assert document["run_status"] == "not_run"
    assert document["device"] == "not run"
    assert document["gpu_name"] is None
    assert document["successes"] is None
    assert document["success_rate"] is None
    assert document["latency_ms"] is None
    assert document["trials_detail"] == []
    assert document["claims_task_success"] is False
    assert document["notes"].startswith("not run:")
    assert "CUDA out of memory" in document["notes"]
    broken = dict(document)
    broken["success_rate"] = 0.0
    assert validate_eval_log(broken)


def test_schema_rejects_sim_only_false_and_extra_fields():
    document = _ran()
    flipped = dict(document)
    flipped["sim_only"] = False
    assert validate_eval_log(flipped)
    extra = dict(document)
    extra["hostname"] = "hidden"
    assert any("hostname" in error for error in validate_eval_log(extra))


def test_write_round_trip(tmp_path):
    document = _ran()
    json_path, md_path = write_eval_logs(tmp_path, document)
    assert json_path.name == "vla_gazebo_eval.json"
    assert md_path.name == "vla_gazebo_eval.md"
    assert "Users" not in json_path.read_text(encoding="utf-8")


def test_launch_file_is_sim_only():
    text = (_PKG_DIR / "launch" / "vla_gazebo_eval.launch.py").read_text(encoding="utf-8")
    assert "isolation_failure" in text
    assert "sim.launch.py" in text
    assert "use_sim_time" in text
    assert "OHHO_ARM_HARDWARE" in text
    assert "robot.launch.py" not in text
    assert 'default_value="false"' in text
    assert "Start the eval driver. Default false leaves the policy disabled." in text
    assert '"default_mode": "teleop"' in text
