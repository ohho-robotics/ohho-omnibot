# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Sim-only VLA eval driver for the Gazebo apartment pick scene.

Scores a trial only when the cube centre ends inside the bin. That test is
``scripts/eval_pick_place.py`` ``cube_in_bin``. This file does not change
PolicyGuard, the muxes, or e-stop. It does not start a hardware launch.

The process refuses to run unless ``ROS_LOCALHOST_ONLY=1`` and
``ROS_DOMAIN_ID`` is a canonical integer from 0 to 232 other than 30, and
unless ``/clock`` shows a Gazebo session. Policy enable stays off until the
scene is ready, and only when ``sim_session`` is true. Control returns to
teleop when the trials finish and on any exit after the policy was enabled.
A failed Stop stays engaged and is retried. If it never confirms teleop with
inference disabled, the process exits non-zero and the log is not a clean run.
"""

from __future__ import annotations

import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
from typing import Any, Mapping, Sequence

from omnibot_lerobot.scripted_vr_pick import (
    HEARTBEAT_TOPIC,
    HOME,
    JOINT_NAMES,
    RAW_ARM_TOPIC,
    ROBOT_FLOOR_Z,
    arm_settled,
    isolation_failure,
    lead_toward,
)
from omnibot_lerobot import pick_tries
from omnibot_lerobot.trial_video import TrialVideo, to_bgr
from omnibot_lerobot.vr_action import positions_for_joints

SCHEMA_NAME = "vla_gazebo_eval.v1.json"
SCHEMA_VERSION = "vla_gazebo_eval.v1"
ISSUE = "OHH-446"
DEFAULT_TASK = "pick up the cube and place it in the bin"
DEFAULT_SEEDS = tuple(range(446, 456))
MAX_JOINT_DELTA_RAD = 0.15
GUARD_REASONS = ("black_frame", "stale_inference")
STOP_ATTEMPTS = 3
PROGRESS_NAME = "progress.jsonl"

IMAGE_TOPICS = {
    "observation.images.wrist": "/camera/wrist/image_raw",
    "observation.images.bev": "/camera/base/bev/image_raw",
}

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Bool, Empty, Float64, String
    from std_srvs.srv import Trigger
except ImportError:  # unit tests and hosts without ROS
    rclpy = None
    Node = object
    DiagnosticArray = Image = JointState = Bool = Float64 = String = object
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None

    class _Vec:
        def __init__(self) -> None:
            self.x = 0.0
            self.y = 0.0
            self.z = 0.0

    class Twist:
        def __init__(self) -> None:
            self.linear = _Vec()
            self.angular = _Vec()


_PICK_PLACE = None


def repo_root() -> Path | None:
    """Walk parents until ``scripts/eval_pick_place.py`` is found."""
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "scripts" / "eval_pick_place.py").is_file():
            return parent
    return None


def pick_place_api():
    """Load the existing pick scorer without importing it as ``__main__``."""
    global _PICK_PLACE
    if _PICK_PLACE is not None:
        return _PICK_PLACE
    root = repo_root()
    if root is None:
        raise RuntimeError(
            "scripts/eval_pick_place.py was not found; the cube-in-bin rule "
            "cannot be scored."
        )
    path = root / "scripts" / "eval_pick_place.py"
    spec = importlib.util.spec_from_file_location("ohh446_eval_pick_place", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    # dataclasses look the module up in sys.modules while the class body runs.
    sys.modules[spec.name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(spec.name, None)
        raise
    _PICK_PLACE = module
    return module


def cube_in_bin(cube: Sequence[float], bin_pose: Sequence[float]) -> bool:
    """True when the cube centre sits inside the open bin.

    Delegates to the existing pick-and-place rule. No other success condition
    is accepted.
    """
    return bool(pick_place_api().cube_in_bin(cube, bin_pose))


def spawn_api():
    """The spawner that recorded the demonstrations, for its other layouts."""
    from ament_index_python.packages import get_package_share_directory

    scripts = os.path.join(get_package_share_directory("omnibot_bringup"), "scripts")
    if scripts not in sys.path:
        sys.path.insert(0, scripts)
    import pick_place_spawn

    return pick_place_spawn


def seeds_from_start(seed_start: int, trials: int) -> list[int]:
    """Inclusive run of ``trials`` seeds beginning at ``seed_start``."""
    count = int(trials)
    if count < 1:
        raise ValueError("trials must be >= 1")
    start = int(seed_start)
    return [start + offset for offset in range(count)]


def percentile_policy(sorted_values: Sequence[float], fraction: float) -> float:
    """Same index as ``policy_node`` diagnostics: ``int(fraction * n) - 1``."""
    index = max(0, int(float(fraction) * len(sorted_values)) - 1)
    return float(sorted_values[index])


def latency_stats(samples_ms: Sequence[float]) -> dict[str, float] | None:
    """Mean, p50, and p95 in milliseconds. Empty input is not a measured run."""
    if not samples_ms:
        return None
    ordered = sorted(float(value) for value in samples_ms)
    return {
        "mean": sum(ordered) / len(ordered),
        "p50": percentile_policy(ordered, 0.50),
        "p95": percentile_policy(ordered, 0.95),
    }


def _round_stats(stats: Mapping[str, float] | None) -> dict[str, float] | None:
    if stats is None:
        return None
    return {key: round(float(stats[key]), 3) for key in ("mean", "p50", "p95")}


def guard_trips(black_frame: int, stale_inference: int) -> dict[str, int]:
    black = int(black_frame)
    stale = int(stale_inference)
    return {
        "black_frame": black,
        "stale_inference": stale,
        "total": black + stale,
    }


def format_device(device: str, gpu_name: str | None) -> str:
    """Device string. CUDA includes the GPU name reported by torch."""
    name = (gpu_name or "").strip()
    if device == "cuda" and name:
        return f"cuda ({name})"
    return device


def _public_text(text: str) -> str:
    """Drop home-directory fragments so a committed log stays impersonal."""
    cleaned = str(text).replace("\\", "/")
    cleaned = re.sub(r"/home/[^/\s]+", "/home/user", cleaned)
    cleaned = re.sub(r"/Users/[^/\s]+", "/Users/user", cleaned)
    cleaned = re.sub(r"C:/Users/[^/\s]+", "C:/Users/user", cleaned)
    return cleaned


def git_sha() -> str:
    override = os.environ.get("OMNIBOT_GIT_SHA", "").strip()
    if re.fullmatch(r"[0-9a-fA-F]{7,40}", override):
        return override.lower()
    root = repo_root()
    if root is None:
        return "unknown"
    try:
        output = subprocess.check_output(
            ["git", "rev-parse", "HEAD"],
            cwd=root,
            text=True,
            stderr=subprocess.DEVNULL,
            timeout=5,
        )
    except (subprocess.SubprocessError, OSError):
        return "unknown"
    sha = output.strip()
    return sha or "unknown"


def utc_now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime())


def schema_path() -> Path:
    here = Path(__file__).resolve()
    candidates = [here.parents[1] / "schemas" / SCHEMA_NAME]
    try:
        from ament_index_python.packages import get_package_share_directory

        candidates.insert(
            0,
            Path(get_package_share_directory("omnibot_lerobot")) / "schemas" / SCHEMA_NAME,
        )
    except Exception:
        pass
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(SCHEMA_NAME)


def load_schema() -> dict[str, Any]:
    return json.loads(schema_path().read_text(encoding="utf-8"))


def _json_type_ok(value: Any, name: str) -> bool:
    if name == "object":
        return isinstance(value, dict)
    if name == "array":
        return isinstance(value, list)
    if name == "string":
        return isinstance(value, str)
    if name == "boolean":
        return isinstance(value, bool)
    if name == "integer":
        return isinstance(value, int) and not isinstance(value, bool)
    if name == "number":
        return isinstance(value, (int, float)) and not isinstance(value, bool)
    if name == "null":
        return value is None
    return False


def _validate_schema(instance: Any, schema: Mapping[str, Any], path: str = "$") -> list[str]:
    """Subset of JSON Schema used by ``vla_gazebo_eval.v1``."""
    if "oneOf" in schema:
        matched = 0
        for option in schema["oneOf"]:
            if not _validate_schema(instance, option, path):
                matched += 1
        if matched != 1:
            return [f"{path} must match exactly one schema"]
        return []

    errors: list[str] = []
    if "const" in schema and instance != schema["const"]:
        errors.append(f"{path} must be {schema['const']!r}")
    if "enum" in schema and instance not in schema["enum"]:
        errors.append(f"{path} must be one of {list(schema['enum'])!r}")

    expected = schema.get("type")
    if expected is not None:
        names = expected if isinstance(expected, list) else [expected]
        if not any(_json_type_ok(instance, name) for name in names):
            errors.append(f"{path} has the wrong type")
            return errors

    if isinstance(instance, str):
        min_length = schema.get("minLength")
        if min_length is not None and len(instance) < int(min_length):
            errors.append(f"{path} is too short")
    if isinstance(instance, (int, float)) and not isinstance(instance, bool):
        if "minimum" in schema and instance < schema["minimum"]:
            errors.append(f"{path} is below {schema['minimum']}")
    if isinstance(instance, list):
        item_schema = schema.get("items")
        if item_schema is not None:
            for index, item in enumerate(instance):
                errors.extend(_validate_schema(item, item_schema, f"{path}[{index}]"))
        if "minItems" in schema and len(instance) < int(schema["minItems"]):
            errors.append(f"{path} is too short")
        if "maxItems" in schema and len(instance) > int(schema["maxItems"]):
            errors.append(f"{path} is too long")
    if isinstance(instance, dict):
        properties = schema.get("properties", {})
        required = schema.get("required", [])
        for key in required:
            if key not in instance:
                errors.append(f"{path}.{key} is required")
        if schema.get("additionalProperties") is False:
            for key in instance:
                if key not in properties:
                    errors.append(f"{path}.{key} is not allowed")
        for key, value in instance.items():
            if key in properties:
                errors.extend(_validate_schema(value, properties[key], f"{path}.{key}"))
    return errors


def semantic_errors(document: Mapping[str, Any]) -> list[str]:
    """Rules the schema cannot express: no invented scores, no success claim."""
    errors: list[str] = []
    if document.get("sim_only") is not True:
        errors.append("sim_only must be true")
    notes = str(document.get("notes") or "")
    status = document.get("run_status")
    if status == "not_run":
        if "not run" not in notes.lower():
            errors.append("not_run notes must contain 'not run'")
        if document.get("successes") is not None or document.get("success_rate") is not None:
            errors.append("not_run must not invent a success count")
        if document.get("latency_ms") is not None or int(document.get("latency_samples") or 0):
            errors.append("not_run must not invent latency")
        if document.get("claims_task_success") is not False:
            errors.append("not_run cannot claim task success")
        if document.get("trials_detail"):
            errors.append("not_run must not include trial rows")
    if document.get("plumbing") and document.get("claims_task_success"):
        errors.append("a plumbing log cannot claim task success")
    if document.get("claims_task_success"):
        rate = document.get("success_rate")
        if not isinstance(rate, (int, float)) or isinstance(rate, bool) or rate <= 0:
            errors.append("claims_task_success requires success_rate > 0")
    guard = document.get("guard_trips") or {}
    if isinstance(guard, dict) and "total" in guard:
        parts = int(guard.get("black_frame", 0)) + int(guard.get("stale_inference", 0))
        if int(guard["total"]) != parts:
            errors.append("guard_trips.total must equal black_frame + stale_inference")
    if status == "ran":
        trials = document.get("trials")
        successes = document.get("successes")
        rate = document.get("success_rate")
        details = document.get("trials_detail")
        seeds = document.get("seeds")
        if not isinstance(details, list) or trials != len(details):
            errors.append("ran trials must match trials_detail")
        if isinstance(seeds, list) and trials != len(seeds):
            errors.append("ran trials must match seeds")
        if isinstance(details, list) and isinstance(successes, int):
            counted = sum(1 for row in details if row.get("success") is True)
            if counted != successes:
                errors.append("successes must match trials_detail")
            if isinstance(trials, int) and trials > 0 and isinstance(rate, (int, float)):
                if abs(float(rate) - (successes / trials)) > 1e-9:
                    errors.append("success_rate must be successes/trials")
        if document.get("guard_active") is True and document.get("max_joint_delta_rad") != MAX_JOINT_DELTA_RAD:
            errors.append("guard_active requires the 0.15 rad joint delta limit")
    return errors


def validate_eval_log(document: Mapping[str, Any], schema: Mapping[str, Any] | None = None) -> list[str]:
    """Return schema and semantic errors. An empty list means the log is valid."""
    spec = load_schema() if schema is None else schema
    errors = _validate_schema(document, spec)
    if not errors:
        errors.extend(semantic_errors(document))
    return errors


def _claims_task_success(plumbing: bool, run_status: str, success_rate: float | None) -> bool:
    if run_status != "ran" or plumbing:
        return False
    if success_rate is None or success_rate <= 0:
        return False
    return True


def _xyz(values: Sequence[float] | None) -> list[float] | None:
    if values is None:
        return None
    return [round(float(value), 6) for value in list(values)[:3]]


def make_trial_row(
    trial: int,
    seed: int,
    success: bool,
    outcome: str,
    duration_s: float,
    black_frame: int,
    stale_inference: int,
    samples_ms: Sequence[float],
    detail: str,
    cube: Sequence[float] | None = None,
    bin_pose: Sequence[float] | None = None,
    inference_errors: int = 0,
) -> dict[str, Any]:
    return {
        "trial": int(trial),
        "seed": int(seed),
        "success": bool(success),
        "outcome": outcome,
        "duration_s": round(float(duration_s), 3),
        "guard_trips": guard_trips(black_frame, stale_inference),
        "inference_errors": int(inference_errors),
        "latency_ms": _round_stats(latency_stats(samples_ms)),
        "detail": _public_text(detail),
        "cube_xyz": _xyz(cube),
        "bin_xyz": _xyz(bin_pose),
    }


def make_eval_document(
    *,
    task: str,
    model_type: str,
    checkpoint: str,
    device: str,
    gpu_name: str | None,
    torch_version: str | None,
    lerobot_version: str | None,
    world: str,
    seeds: Sequence[int],
    run_status: str,
    notes: str,
    plumbing: bool = False,
    trials_detail: Sequence[Mapping[str, Any]] | None = None,
    samples_ms: Sequence[float] | None = None,
    latency_source: str | None = None,
    diagnostics_latency_ms: Mapping[str, Any] | None = None,
    black_frame: int = 0,
    stale_inference: int = 0,
    inference_errors: int = 0,
    git_sha_value: str | None = None,
    timestamp_utc: str | None = None,
    camera_frames_seen: bool = False,
    policy_commands_seen: int = 0,
    policy_commands_forwarded: int = 0,
    guard_active: bool = False,
    max_observed_joint_delta_rad: float | None = None,
    final_control_mode: str = "",
    final_policy_enabled: bool | None = None,
    not_run_reason: str | None = None,
    try_set: str | None = None,
) -> dict[str, Any]:
    """Build a schema-valid log. A run that did not happen stores no scores."""
    seed_list = [int(seed) for seed in seeds]
    rows = [dict(row) for row in (trials_detail or [])]
    is_plumbing = bool(plumbing) or str(model_type).startswith("reference_")
    if run_status == "not_run":
        reason = not_run_reason or notes or "unspecified"
        text = _public_text(reason.strip())
        if "not run" not in text.lower():
            text = "not run: " + text
        successes = None
        success_rate = None
        latency = None
        sample_count = 0
        source = None
        rows = []
        claims = False
    elif run_status == "ran":
        text = _public_text(notes.strip())
        successes = sum(1 for row in rows if row.get("success") is True)
        success_rate = (successes / len(rows)) if rows else None
        measured = latency_stats(samples_ms or [])
        latency = _round_stats(measured)
        sample_count = 0 if measured is None else len(list(samples_ms or []))
        source = latency_source if latency is not None else None
        if is_plumbing:
            text = (
                text
                + " Plumbing check with a tiny CPU backend. This log does not "
                "claim the pick-and-place task succeeded."
            ).strip()
        claims = _claims_task_success(is_plumbing, run_status, success_rate)
    else:
        raise ValueError(f"run_status must be ran or not_run, got {run_status!r}")

    diagnostics = None
    if run_status == "ran" and diagnostics_latency_ms:
        diagnostics = {
            "mean": diagnostics_latency_ms.get("mean"),
            "p50": diagnostics_latency_ms.get("p50"),
            "p95": diagnostics_latency_ms.get("p95"),
        }

    shown_device = "not run" if run_status == "not_run" else format_device(device, gpu_name)
    return {
        "schema_version": SCHEMA_VERSION,
        "issue": ISSUE,
        "task": task,
        "model_type": model_type,
        "checkpoint": checkpoint,
        "device": shown_device,
        "gpu_name": None if run_status == "not_run" else (gpu_name or None),
        "torch_version": torch_version,
        "lerobot_version": lerobot_version,
        "world": world,
        "seeds": seed_list,
        "try_set": try_set if run_status == "ran" else None,
        "trials": len(seed_list),
        "successes": successes,
        "success_rate": success_rate,
        "latency_ms": latency,
        "latency_samples": sample_count,
        "latency_source": source,
        "diagnostics_latency_ms": diagnostics,
        "guard_trips": guard_trips(black_frame, stale_inference) if run_status == "ran" else guard_trips(0, 0),
        "inference_errors": int(inference_errors) if run_status == "ran" else 0,
        "git_sha": git_sha_value or git_sha(),
        "timestamp_utc": timestamp_utc or utc_now(),
        "sim_only": True,
        "run_status": run_status,
        "claims_task_success": claims,
        "plumbing": is_plumbing,
        "notes": text,
        "trials_detail": rows,
        "camera_frames_seen": bool(camera_frames_seen) if run_status == "ran" else False,
        "policy_commands_seen": int(policy_commands_seen) if run_status == "ran" else 0,
        "policy_commands_forwarded": int(policy_commands_forwarded) if run_status == "ran" else 0,
        "guard_active": bool(guard_active) if run_status == "ran" else False,
        "max_joint_delta_rad": MAX_JOINT_DELTA_RAD,
        "max_observed_joint_delta_rad": (
            None
            if run_status != "ran" or max_observed_joint_delta_rad is None
            else round(float(max_observed_joint_delta_rad), 6)
        ),
        "final_control_mode": final_control_mode,
        "final_policy_enabled": final_policy_enabled,
    }


def render_markdown(document: Mapping[str, Any]) -> str:
    """Human summary of one eval log. Numbers come from the JSON document."""
    latency = document.get("latency_ms") or {}
    if latency:
        latency_text = (
            f"{latency.get('mean')} / {latency.get('p50')} / {latency.get('p95')}"
        )
    else:
        latency_text = "not measured"
    guard = document.get("guard_trips") or {}
    rate = document.get("success_rate")
    rate_text = "not measured" if rate is None else f"{float(rate):.3f}"
    successes = document.get("successes")
    success_text = "not measured" if successes is None else str(successes)
    lines = [
        f"# {document.get('issue')} VLA Gazebo eval",
        "",
        f"- Status: {document.get('run_status')}",
        f"- Task: {document.get('task')}",
        f"- Model: {document.get('model_type')}",
        f"- Checkpoint: {document.get('checkpoint')}",
        f"- Device: {document.get('device')}",
        f"- GPU: {document.get('gpu_name')}",
        f"- Torch: {document.get('torch_version')}",
        f"- LeRobot: {document.get('lerobot_version')}",
        f"- World: {document.get('world')}",
        f"- Seeds: {document.get('seeds')}",
        f"- Test set: {document.get('try_set')}",
        f"- Trials: {document.get('trials')}",
        f"- Successes: {success_text}",
        f"- Success rate: {rate_text}",
        f"- Latency mean / p50 / p95 (ms): {latency_text}",
        f"- Latency source: {document.get('latency_source')}",
        (
            "- Guard trips: "
            f"black_frame={guard.get('black_frame')} "
            f"stale_inference={guard.get('stale_inference')} "
            f"total={guard.get('total')}"
        ),
        f"- Inference errors: {document.get('inference_errors')}",
        f"- Guard active: {document.get('guard_active')}",
        f"- Claims task success: {document.get('claims_task_success')}",
        f"- Plumbing: {document.get('plumbing')}",
        f"- Sim only: {document.get('sim_only')}",
        f"- Final control mode: {document.get('final_control_mode')}",
        f"- Final policy enabled: {document.get('final_policy_enabled')}",
        f"- Git: {document.get('git_sha')}",
        f"- Timestamp UTC: {document.get('timestamp_utc')}",
        "",
        "## Notes",
        "",
        str(document.get("notes") or ""),
        "",
        "## Trials",
        "",
        "| Trial | Seed | Outcome | Success | Duration (s) | Guard trips | Latency mean (ms) |",
        "| --- | --- | --- | --- | --- | --- | --- |",
    ]
    for row in document.get("trials_detail") or []:
        row_latency = row.get("latency_ms") or {}
        mean = row_latency.get("mean", "")
        trips = (row.get("guard_trips") or {}).get("total", "")
        lines.append(
            f"| {row.get('trial')} | {row.get('seed')} | {row.get('outcome')} | "
            f"{row.get('success')} | {row.get('duration_s')} | {trips} | {mean} |"
        )
    if not document.get("trials_detail"):
        lines.append("| | | | | | | |")
    lines.append("")
    return "\n".join(lines)


def render_results_table(documents: Sequence[Mapping[str, Any]]) -> str:
    """One row per eval log, for ``docs/vla-gazebo-eval.md``."""
    lines = [
        "| Model | Checkpoint | Device | Trials | Successes | Success rate | Latency mean / p50 / p95 (ms) | Guard trips | Status |",
        "| --- | --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for document in documents:
        latency = document.get("latency_ms") or {}
        if latency:
            latency_text = f"{latency.get('mean')} / {latency.get('p50')} / {latency.get('p95')}"
        else:
            latency_text = "not measured"
        rate = document.get("success_rate")
        rate_text = "not measured" if rate is None else f"{float(rate):.3f}"
        successes = document.get("successes")
        success_text = "not measured" if successes is None else str(successes)
        guard = document.get("guard_trips") or {}
        lines.append(
            f"| {document.get('model_type')} | {document.get('checkpoint')} | "
            f"{document.get('device')} | {document.get('trials')} | {success_text} | "
            f"{rate_text} | {latency_text} | {guard.get('total')} | "
            f"{document.get('run_status')} |"
        )
    return "\n".join(lines)


def write_eval_logs(directory: Path | str, document: Mapping[str, Any]) -> tuple[Path, Path]:
    """Validate, then write JSON and Markdown. Refuses an invalid document."""
    errors = validate_eval_log(document)
    if errors:
        raise ValueError("eval log is invalid: " + "; ".join(errors))
    folder = Path(directory)
    folder.mkdir(parents=True, exist_ok=True)
    json_path = folder / "vla_gazebo_eval.json"
    md_path = folder / "vla_gazebo_eval.md"
    json_path.write_text(
        json.dumps(document, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    md_path.write_text(render_markdown(document), encoding="utf-8")
    return json_path, md_path


def _output_dir_from_argv(argv: Sequence[str] | None) -> Path:
    text = " ".join(argv if argv is not None else sys.argv)
    match = re.search(r"output_dir:=(\S+)", text)
    if match:
        return Path(match.group(1))
    return Path("/tmp/omnibot-vla-gazebo-eval")


def write_not_run_file(directory: Path | str, reason: str, **kwargs: Any) -> tuple[Path, Path]:
    """Persist a not-run log. Used when the driver stops before any trial."""
    document = make_eval_document(
        task=kwargs.get("task", DEFAULT_TASK),
        model_type=kwargs.get("model_type", "unknown"),
        checkpoint=kwargs.get("checkpoint", ""),
        device="not run",
        gpu_name=None,
        torch_version=kwargs.get("torch_version"),
        lerobot_version=kwargs.get("lerobot_version"),
        world=kwargs.get("world", "apartment"),
        seeds=kwargs.get("seeds", list(DEFAULT_SEEDS)),
        run_status="not_run",
        notes="",
        not_run_reason=reason,
        plumbing=bool(kwargs.get("plumbing", False)),
        git_sha_value=kwargs.get("git_sha_value"),
        timestamp_utc=kwargs.get("timestamp_utc"),
        final_control_mode=str(kwargs.get("final_control_mode", "")),
        final_policy_enabled=kwargs.get("final_policy_enabled", None),
    )
    return write_eval_logs(directory, document)


class VlaGazeboEval(Node):
    """Publish the headset Start path, score cube-in-bin, then return to teleop."""

    # Which arm source the mux forwards: rl_arm_node, or policy_node.
    _arm_source = "policy"

    def __init__(self) -> None:
        super().__init__("vla_gazebo_eval")
        self.declare_parameter("sim_session", False)
        self.declare_parameter("output_dir", "/tmp/omnibot-vla-gazebo-eval")
        self.declare_parameter("task", DEFAULT_TASK)
        self.declare_parameter("model_type", "smolvla")
        self.declare_parameter("checkpoint", "lerobot/smolvla_base")
        self.declare_parameter("device", "cuda")
        self.declare_parameter("trials", 10)
        self.declare_parameter("seed_start", 446)
        self.declare_parameter("trial_timeout_s", 45.0)
        self.declare_parameter("ready_timeout_s", 240.0)
        self.declare_parameter("world", "apartment")
        self.declare_parameter("plumbing", False)
        self.declare_parameter("layout", "standard")
        self.declare_parameter("record_video", False)
        self.declare_parameter("spawn_x", 0.20)
        self.declare_parameter("spawn_y", 1.6575)
        self.declare_parameter("spawn_z", 0.05)
        self.declare_parameter("spawn_yaw", -1.5707963267948966)

        self._output_dir = Path(str(self.get_parameter("output_dir").value))
        self._task = str(self.get_parameter("task").value)
        self._model_type = str(self.get_parameter("model_type").value)
        if self._model_type == "rl_arm":
            self._arm_source = "rl_arm"
        self._checkpoint = str(self.get_parameter("checkpoint").value)
        self._device = str(self.get_parameter("device").value)
        self._trials = int(self.get_parameter("trials").value)
        self._seed_start = int(self.get_parameter("seed_start").value)
        self._trial_timeout_s = float(self.get_parameter("trial_timeout_s").value)
        self._ready_timeout_s = float(self.get_parameter("ready_timeout_s").value)
        self._world = str(self.get_parameter("world").value)
        self._plumbing = bool(self.get_parameter("plumbing").value)
        self._spawn = (
            float(self.get_parameter("spawn_x").value),
            float(self.get_parameter("spawn_y").value),
            float(self.get_parameter("spawn_z").value),
            float(self.get_parameter("spawn_yaw").value),
        )
        self._sim_session = bool(self.get_parameter("sim_session").value)
        self._layout = str(self.get_parameter("layout").value)
        self._record_video = bool(self.get_parameter("record_video").value)
        self._video: TrialVideo | None = None

        self._lock = threading.Lock()
        self._runtime: dict[str, Any] | None = None
        self._clock_seen = False
        self._sim_time: float | None = None
        self._measured: list[float] | None = None
        self._images: dict[str, bool] = {}
        self._guard_counts = {"black_frame": 0, "stale_inference": 0}
        self._inference_errors = 0
        self._samples_ms: list[float] = []
        self._diagnostics: dict[str, float | None] = {}
        self._policy_commands_seen = 0
        self._policy_commands_forwarded = 0
        self._last_policy_positions: list[float] | None = None
        self._max_joint_delta: float | None = None
        self._guard_violated = False
        self._control_mode = ""
        self._arm_mode = ""
        self._enable_state: bool | None = None
        self._policy_engaged = False
        self._arm_mode_restore = "policy"
        self._stop_interrupted = False
        self._abort_logged = False

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        best_effort = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self._task_pub = self.create_publisher(String, "/policy/task", 10)
        self._enable_pub = self.create_publisher(Bool, "/policy/enable", 10)
        self._arm_mode_pub = self.create_publisher(String, "/arm/cmd_mode", 10)
        self._control_pub = self.create_publisher(String, "/control_mode", 10)
        self._base_pub = self.create_publisher(Twist, "/cmd_vel/vla", 10)
        self._teleop_arm_pub = self.create_publisher(JointState, RAW_ARM_TOPIC, 10)
        self._heartbeat_pub = self.create_publisher(Empty, HEARTBEAT_TOPIC, 10)
        self._estop_reset = self.create_client(Trigger, "/ohho/estop_reset")
        self.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        self._bool = Bool
        self._string = String
        self._twist = Twist
        self.create_subscription(String, "/policy/runtime", self._on_runtime, latched)
        self.create_subscription(String, "/policy/guard_event", self._on_guard, 10)
        self.create_subscription(Float64, "/policy/inference_ms", self._on_inference_ms, 10)
        self.create_subscription(DiagnosticArray, "/diagnostics", self._on_diagnostics, 10)
        commands = "/arm/joint_commands/" + ("rl" if self._arm_source == "rl_arm" else "policy")
        self.create_subscription(JointState, commands, self._on_policy_arm, 10)
        self.create_subscription(JointState, "/arm/joint_commands/out", self._on_arm_out, 10)
        self.create_subscription(String, "/control_mode/active", self._on_control_mode, 10)
        self.create_subscription(String, "/arm/cmd_mode/active", self._on_arm_mode, 10)
        self.create_subscription(Bool, "/policy/enable", self._on_enable, 10)
        for key, topic in IMAGE_TOPICS.items():
            self.create_subscription(
                Image, topic, lambda msg, image_key=key: self._on_image(image_key, msg), 10
            )
        try:
            from rosgraph_msgs.msg import Clock
        except ImportError:
            Clock = None
        if Clock is not None:
            self.create_subscription(Clock, "/clock", self._on_clock, 10)
            self.create_subscription(Clock, "/clock", self._on_clock, best_effort)

    def run_eval(self) -> int:
        self._stop_interrupted = False
        self._abort_logged = False
        code = 2
        try:
            code = self._run_eval()
        except KeyboardInterrupt:
            if not self._abort_logged:
                self._abort_after_stop("KeyboardInterrupt")
            raise
        except Exception as exc:
            self.get_logger().error(f"eval failed: {exc}")
            if not self._abort_logged:
                self._abort_after_stop(f"{type(exc).__name__}: {exc}")
            code = 2
        finally:
            if not self._stop_interrupted and self._stop_owed():
                extra = self._release_policy()
                if code == 0 and self._stop_owed() and not self._abort_logged:
                    self._write_not_run(
                        extra or "policy stop failed",
                        runtime=self._runtime_map(),
                    )
                    code = 2
        if self._stop_interrupted:
            raise KeyboardInterrupt
        if code == 0 and self._stop_owed():
            return 2
        return code

    def _runtime_map(self) -> Mapping[str, Any] | None:
        runtime = self._runtime
        if isinstance(runtime, dict):
            return runtime
        return None

    def _abort_after_stop(self, reason: str) -> None:
        """Return control to teleop, then write the not-run log."""
        note = self._release_policy()
        if note:
            reason = f"{reason}; {note}"
        self._write_not_run(reason, runtime=self._runtime_map())
        self._abort_logged = True

    def _live_policy_on(self) -> bool:
        return self._control_mode == "vla" or self._enable_state is True

    def _stop_owed(self) -> bool:
        """True while this process still has to finish headset Stop."""
        return self._policy_engaged or self._live_policy_on()

    def _stop_confirmed(self) -> bool:
        return self._control_mode == "teleop" and self._enable_state is False

    def _stop_failure_note(self, note: str) -> str:
        actual = (
            "return to teleop left "
            f"control={self._control_mode or 'unknown'!r} "
            f"policy_enabled={self._enable_state!r}"
        )
        if note:
            return f"{note}; {actual}"
        return actual

    def _stop_policy(self, force: bool = False) -> str:
        """Publish headset Stop once, if the policy is engaged or still live.

        Engagement clears only after Stop's publishes return and the mux
        confirms teleop with inference disabled. A failed attempt stays
        engaged so a later abort or finalizer can force another try.
        KeyboardInterrupt is recorded and re-raised by ``run_eval`` after
        the log is written.
        """
        if not force and not self._stop_owed():
            return ""
        if self._live_policy_on():
            self._policy_engaged = True
        note = ""
        published = False
        try:
            self._return_to_teleop()
            published = True
        except KeyboardInterrupt:
            self._stop_interrupted = True
            note = "return to teleop failed: KeyboardInterrupt"
        except Exception as exc:
            note = f"return to teleop failed: {type(exc).__name__}: {exc}"
        if published and self._stop_confirmed():
            self._policy_engaged = False
            return ""
        self._policy_engaged = True
        return self._stop_failure_note(note)

    def _release_policy(self) -> str:
        """Retry Stop while it is still owed. The bound keeps a dead mux from spinning."""
        note = ""
        for _attempt in range(STOP_ATTEMPTS):
            if self._stop_interrupted or not self._stop_owed():
                break
            note = self._stop_policy(force=True)
        return note

    def _run_eval(self) -> int:
        if os.environ.get("OHHO_ARM_HARDWARE"):
            self._write_not_run("OHHO_ARM_HARDWARE is set. This eval is simulation only.")
            return 3
        failure = isolation_failure()
        if failure:
            self._write_not_run(failure)
            return 3
        if not self._sim_session:
            self._write_not_run(
                "sim_session is false. Refusing to enable a policy outside Gazebo."
            )
            return 3

        runtime = self._wait_runtime()
        if runtime is None:
            self._write_not_run(
                f"policy_node did not publish /policy/runtime within "
                f"{self._ready_timeout_s:.0f}s"
            )
            return 2
        if runtime.get("dummy") or not runtime.get("loaded"):
            reason = runtime.get("error") or "policy adapter did not load"
            self._write_not_run(f"policy did not load: {reason}", runtime=runtime)
            return 2
        reported_delta = float(runtime.get("max_joint_delta_rad", -1))
        # rl_arm_node moves less per command than the guard allows.
        within = 0.0 < reported_delta <= MAX_JOINT_DELTA_RAD + 1e-6
        exact = abs(reported_delta - MAX_JOINT_DELTA_RAD) <= 1e-6
        if not (within if self._arm_source == "rl_arm" else exact):
            self._write_not_run(
                f"policy_node max_joint_delta_rad is {reported_delta}, expected 0.15. "
                "Refusing to run with a different joint-delta guard.",
                runtime=runtime,
            )
            return 2

        scene_error = self._wait_scene(runtime)
        if scene_error:
            self._write_not_run(scene_error, runtime=runtime)
            return 2

        if self._arm_mode in ("policy", "rl_arm"):
            self._arm_mode_restore = self._arm_mode
        else:
            self._arm_mode_restore = "policy"
        self._hold_teleop()
        seeds = seeds_from_start(self._seed_start, self._trials)
        try_set = None
        if pick_tries.is_full_set(seeds, self._layout, self._trial_timeout_s):
            moved = pick_tries.moved_tries(spawn_api().layout_for_seed)
            if moved:
                self._write_not_run(
                    f"the scene for tries {moved} no longer matches "
                    f"{pick_tries.NAME}.json, so the score would not compare",
                    runtime=runtime,
                )
                return 2
            try_set = pick_tries.NAME
        rows = []
        for index, seed in enumerate(seeds, start=1):
            self.get_logger().info(f"trial {index} seed {seed}")
            self._report({"event": "trial_started", "trial": index, "seed": seed})
            self._start_video(index)
            video = None
            try:
                row = self._run_trial(index, seed)
            finally:
                video = self._finish_video()
            rows.append(row)
            self._report({"event": "trial_finished", "video": video, **row})
        cleanup_note = self._release_policy()
        if self._stop_owed() or cleanup_note:
            reason = cleanup_note or (
                "return to teleop left "
                f"control={self._control_mode or 'unknown'!r} "
                f"policy_enabled={self._enable_state!r}"
            )
            self._write_not_run(reason, runtime=runtime)
            return 2
        final_mode = self._control_mode
        final_enable = self._enable_state
        samples, black, stale, errors = self._snapshot_counts()
        diagnostics = dict(self._diagnostics)
        frames = bool(self._required_keys(runtime)) and self._frames_ready(runtime)
        with self._lock:
            commands_seen = self._policy_commands_seen
            forwarded = self._policy_commands_forwarded
            observed_delta = self._max_joint_delta
            violated = self._guard_violated
        guard_active = not violated
        if observed_delta is not None and observed_delta > MAX_JOINT_DELTA_RAD + 1e-3:
            guard_active = False
        notes = (
            "Scored only by cube_in_bin from scripts/eval_pick_place.py. "
            "PolicyGuard limits were not changed. "
            "Trial time limits and durations are Gazebo seconds. "
            f"Scene layout: {self._layout}."
        )
        if self._arm_source == "rl_arm":
            notes += (
                " The policy was given the exact cube and bin poses by the simulator."
                " It saw no camera, unlike the camera policies."
            )
        if not samples:
            notes += " No /policy/inference_ms samples were published."
        document = make_eval_document(
            task=self._task,
            model_type=str(runtime.get("model_type") or self._model_type),
            checkpoint=str(runtime.get("checkpoint") or self._checkpoint),
            device=str(runtime.get("device") or self._device),
            gpu_name=runtime.get("gpu_name"),
            torch_version=runtime.get("torch_version"),
            lerobot_version=runtime.get("lerobot_version"),
            world=self._world,
            seeds=seeds,
            run_status="ran",
            notes=notes,
            plumbing=self._plumbing,
            trials_detail=rows,
            samples_ms=samples,
            latency_source="/policy/inference_ms" if samples else None,
            diagnostics_latency_ms=diagnostics or None,
            black_frame=black,
            stale_inference=stale,
            inference_errors=errors,
            camera_frames_seen=frames,
            policy_commands_seen=commands_seen,
            policy_commands_forwarded=forwarded,
            guard_active=guard_active,
            max_observed_joint_delta_rad=observed_delta,
            final_control_mode=final_mode,
            final_policy_enabled=final_enable,
            try_set=try_set,
        )
        json_path, _md_path = write_eval_logs(self._output_dir, document)
        self.get_logger().info(
            f"EVIDENCE run_status=ran successes={document['successes']} "
            f"success_rate={document['success_rate']} log={json_path.name}"
        )
        return 0

    def _report(self, event: Mapping[str, Any]) -> None:
        """Append one line of live progress. Never fails a trial."""
        try:
            self._output_dir.mkdir(parents=True, exist_ok=True)
            with (self._output_dir / PROGRESS_NAME).open("a", encoding="utf8") as log:
                log.write(json.dumps(event) + "\n")
        except OSError as exc:
            self.get_logger().error(f"progress was not written: {exc}")

    def _start_video(self, trial: int) -> None:
        if getattr(self, "_record_video", False):
            self._video = TrialVideo(
                self._output_dir / f"trial-{trial:03d}.mp4", list(IMAGE_TOPICS)
            )

    def _finish_video(self) -> str | None:
        """Close the trial's video. A video fault never changes a score."""
        video, self._video = getattr(self, "_video", None), None
        if video is None:
            return None
        try:
            return video.close()
        except Exception as exc:
            self.get_logger().error(f"trial video was not saved: {exc}")
            return None

    def _film(self, key: str, msg: Image, data: bytes) -> None:
        video = getattr(self, "_video", None)
        if video is None:
            return
        try:
            frame = to_bgr(msg.encoding, msg.width, msg.height, msg.step, data)
            video.add(key, frame, self._now())
        except Exception as exc:
            self._video = None
            self.get_logger().error(f"trial video stopped: {exc}")

    def _write_not_run(self, reason: str, runtime: Mapping[str, Any] | None = None) -> None:
        seeds = seeds_from_start(self._seed_start, self._trials)
        info = dict(runtime or {})
        try:
            json_path, _md_path = write_not_run_file(
                self._output_dir,
                reason,
                task=self._task,
                model_type=str(info.get("model_type") or self._model_type),
                checkpoint=str(info.get("checkpoint") or self._checkpoint),
                torch_version=info.get("torch_version"),
                lerobot_version=info.get("lerobot_version"),
                world=self._world,
                seeds=seeds,
                plumbing=self._plumbing or str(self._model_type).startswith("reference_"),
                final_control_mode=self._control_mode,
                final_policy_enabled=self._enable_state,
            )
        except Exception as exc:
            self.get_logger().error(f"could not write not-run log: {exc}")
            return
        self.get_logger().error(f"EVIDENCE run_status=not_run log={json_path.name} reason={reason}")

    def _spin_sleep(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if rclpy is None or not rclpy.ok():
                break
            rclpy.spin_once(self, timeout_sec=0.05)

    def _wait_until(self, timeout_s: float, ready) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if ready():
                return True
            self._spin_sleep(0.1)
        return ready()

    def _wait_runtime(self) -> dict[str, Any] | None:
        self._wait_until(self._ready_timeout_s, lambda: self._runtime is not None)
        return self._runtime

    def _wait_scene(self, runtime: Mapping[str, Any]) -> str | None:
        def ready() -> bool:
            return (
                self._clock_seen
                and self._measured is not None
                and self._frames_ready(runtime)
                and self._poses_present()
            )

        if self._wait_until(self._ready_timeout_s, ready):
            return None
        missing = []
        if not self._clock_seen:
            missing.append("/clock")
        if self._measured is None:
            missing.append("arm joint positions")
        if not self._frames_ready(runtime):
            missing.append("non-black camera frames " + ",".join(self._required_keys(runtime)))
        if not self._poses_present():
            missing.append("cube and bin poses")
        return (
            "Gazebo scene was not ready (" + ", ".join(missing) + "). "
            "Refusing to enable the policy."
        )

    def _required_keys(self, runtime: Mapping[str, Any]) -> list[str]:
        keys = runtime.get("image_keys")
        if not keys and self._arm_source != "rl_arm":
            keys = list(IMAGE_TOPICS)
        keys = keys or []
        return [str(key) for key in keys]

    def _frames_ready(self, runtime: Mapping[str, Any]) -> bool:
        with self._lock:
            flags = dict(self._images)
        return all(flags.get(key) for key in self._required_keys(runtime))

    def _poses_present(self) -> bool:
        cube, bin_pose, _error = self._read_poses()
        return cube is not None and bin_pose is not None

    def _publish_for(self, seconds: float, callback) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            callback()
            self._spin_sleep(0.05)

    def _hold_teleop(self) -> None:
        def publish() -> None:
            mode = self._string()
            mode.data = "teleop"
            arm = self._string()
            arm.data = "policy"
            enabled = self._bool()
            enabled.data = False
            self._control_pub.publish(mode)
            self._enable_pub.publish(enabled)
            self._arm_mode_pub.publish(arm)

        self._publish_for(0.3, publish)

    def _enable_policy(self) -> None:
        """Headset Start order: task, enable, arm mode policy, control mode vla."""
        self._policy_engaged = True

        def publish() -> None:
            task = self._string()
            task.data = self._task
            enabled = self._bool()
            enabled.data = True
            arm = self._string()
            arm.data = self._arm_source
            mode = self._string()
            mode.data = "vla"
            self._task_pub.publish(task)
            self._enable_pub.publish(enabled)
            self._arm_mode_pub.publish(arm)
            self._control_pub.publish(mode)

        self._publish_for(0.5, publish)
        self._wait_until(
            3.0,
            lambda: self._control_mode == "vla" and self._arm_mode == self._arm_source,
        )

    def _return_to_teleop(self) -> tuple[str, bool | None]:
        """Headset Stop: teleop, disable, zero base, restore the arm mode.

        A zero joint target is not published. That would move the arm and
        would change the 0.15 rad guard record. Teleop stops the arm stream.
        """

        def publish() -> None:
            mode = self._string()
            mode.data = "teleop"
            enabled = self._bool()
            enabled.data = False
            self._control_pub.publish(mode)
            self._enable_pub.publish(enabled)
            self._publish_zero_base()
            arm = self._string()
            arm.data = self._arm_mode_restore
            self._arm_mode_pub.publish(arm)

        self._publish_for(0.6, publish)
        self._wait_until(
            3.0,
            lambda: self._control_mode == "teleop" and self._enable_state is False,
        )
        return self._control_mode, self._enable_state

    def _publish_zero_base(self) -> None:
        msg = self._twist()
        msg.linear.x = 0.0
        msg.linear.y = 0.0
        msg.angular.z = 0.0
        self._base_pub.publish(msg)

    def _hold_after_trial(self) -> None:
        try:
            self._hold_teleop()
        except KeyboardInterrupt:
            raise
        except Exception as exc:
            self.get_logger().error(f"hold teleop failed: {exc}")

    def _run_trial(self, trial: int, seed: int) -> dict[str, Any]:
        self._hold_teleop()
        home_error = self._home_arm() if self._layout == "low" else ""
        self._hold_teleop()
        pose_error = "; ".join(filter(None, (home_error, self._move_scene(seed))))
        self._spin_sleep(0.3)
        # The guard resets its baseline when inference is enabled. Do not
        # compare the first command of this trial with the previous trial.
        with self._lock:
            self._last_policy_positions = None
            black_before = self._guard_counts["black_frame"]
            stale_before = self._guard_counts["stale_inference"]
            sample_before = len(self._samples_ms)
            errors_before = self._inference_errors
        try:
            self._enable_policy()
            started = self._now()
            deadline = started + self._trial_timeout_s
            # Gazebo time stops if Gazebo does. This ends the trial anyway.
            wall_deadline = time.monotonic() + max(60.0, 30.0 * self._trial_timeout_s)
            cube = None
            bin_pose = None
            next_pose = started
            outcome = "timeout"
            success = False
            detail = "timeout before the cube was in the bin"
            while self._now() < deadline and time.monotonic() < wall_deadline:
                now = self._now()
                if now >= next_pose:
                    cube, bin_pose, read_error = self._read_poses()
                    next_pose = now + 1.0
                    if read_error and cube is None:
                        detail = read_error
                if cube is not None and bin_pose is not None and cube_in_bin(cube, bin_pose):
                    # Still there a second later: not a cube passing through.
                    settle = self._now()
                    while self._now() - settle < 1.0 and time.monotonic() < wall_deadline:
                        self._spin_sleep(0.1)
                    cube, bin_pose, _ = self._read_poses()
                    if cube is None or bin_pose is None or not cube_in_bin(cube, bin_pose):
                        continue
                    success = True
                    outcome = "success"
                    detail = "cube in bin"
                    break
                self._spin_sleep(0.1)
            else:
                cube, bin_pose, read_error = self._read_poses()
                if cube is None or bin_pose is None:
                    outcome = "pose_unread"
                    success = False
                    detail = read_error or "Gazebo pose topic did not include the cube and the bin"
                elif cube_in_bin(cube, bin_pose):
                    success = True
                    outcome = "success"
                    detail = "cube in bin"
                else:
                    outcome = "timeout"
                    success = False
                    detail = "timeout before the cube was in the bin"
            if pose_error:
                detail = f"{detail}; {pose_error}"
            with self._lock:
                black = self._guard_counts["black_frame"] - black_before
                stale = self._guard_counts["stale_inference"] - stale_before
                samples = list(self._samples_ms[sample_before:])
                errors = self._inference_errors - errors_before
            return make_trial_row(
                trial,
                seed,
                success,
                outcome,
                self._now() - started,
                black,
                stale,
                samples,
                detail,
                cube,
                bin_pose,
                errors,
            )
        finally:
            self._hold_after_trial()

    def _move_scene(self, seed: int) -> str:
        try:
            api = pick_place_api()
            if self._layout == "standard":
                layout = api.layout_for_seed(seed)
            else:
                layout = spawn_api().layout_for_seed(seed, self._layout)
            spawn = list(self._spawn)
            if self._layout == "low":
                spawn[2] = ROBOT_FLOOR_Z
            robot = api.SpawnPose("omnibot", *spawn)
            calls = [
                api.set_pose_call(self._world, layout.cube),
                api.set_pose_call(self._world, layout.bin),
                api.set_pose_call(self._world, robot),
            ]
        except Exception as exc:
            return f"scene reset was not planned: {exc}"
        errors = []
        for call in calls:
            try:
                self._run_command(list(call.argv), timeout=10)
            except Exception as exc:
                errors.append(str(exc))
        if errors:
            return "gz set_pose failed: " + "; ".join(errors)[:400]
        return ""

    def _read_poses(self) -> tuple[tuple[float, float, float] | None, tuple[float, float, float] | None, str]:
        error = ""
        # Gazebo's topic reader crashes now and then. Another try usually works.
        for _ in range(3):
            try:
                api = pick_place_api()
                text = self._run_command(list(api.pose_topic_argv(self._world)), timeout=8)
                poses = api.parse_pose_text(text or "")
                return poses.get(api.CUBE_NAME), poses.get(api.BIN_NAME), ""
            except Exception as exc:
                error = f"pose read failed: {exc}"
        return None, None, error

    def _run_command(self, argv: list[str], timeout: float) -> str:
        completed = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )
        if completed.returncode != 0:
            detail = (completed.stderr or completed.stdout or "").strip()
            raise RuntimeError(detail[:300] or f"exit {completed.returncode}")
        return completed.stdout

    def _snapshot_counts(self) -> tuple[list[float], int, int, int]:
        with self._lock:
            return (
                list(self._samples_ms),
                self._guard_counts["black_frame"],
                self._guard_counts["stale_inference"],
                self._inference_errors,
            )

    def _on_runtime(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict):
            self._runtime = payload

    def _on_guard(self, msg: String) -> None:
        reason = msg.data.strip()
        with self._lock:
            if reason in self._guard_counts:
                self._guard_counts[reason] += 1
            elif reason == "inference_error":
                self._inference_errors += 1

    def _on_inference_ms(self, msg: Float64) -> None:
        with self._lock:
            self._samples_ms.append(float(msg.data))

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        found: dict[str, float | None] = {}
        for status in msg.status:
            if status.name != "policy/inference_ms":
                continue
            values = {item.key: item.value for item in status.values}
            for key, field in (("mean", "mean_ms"), ("p50", "p50_ms"), ("p95", "p95_ms")):
                raw = values.get(field)
                try:
                    found[key] = None if raw is None else float(raw)
                except ValueError:
                    found[key] = None
        if found:
            self._diagnostics = found

    def _on_policy_arm(self, msg: JointState) -> None:
        positions = [float(value) for value in list(msg.position)[:6]]
        with self._lock:
            self._policy_commands_seen += 1
            previous = self._last_policy_positions
            self._last_policy_positions = positions
            if previous is None or len(previous) != len(positions):
                return
            delta = max(abs(left - right) for left, right in zip(previous, positions))
            if self._max_joint_delta is None or delta > self._max_joint_delta:
                self._max_joint_delta = delta
            if delta > MAX_JOINT_DELTA_RAD + 1e-3:
                self._guard_violated = True

    def _on_arm_out(self, msg: JointState) -> None:
        del msg
        with self._lock:
            if self._control_mode == "vla" and self._arm_mode == self._arm_source:
                self._policy_commands_forwarded += 1

    def _on_control_mode(self, msg: String) -> None:
        self._control_mode = msg.data.strip().lower()

    def _on_arm_mode(self, msg: String) -> None:
        self._arm_mode = msg.data.strip().lower()

    def _on_enable(self, msg: Bool) -> None:
        self._enable_state = bool(msg.data)

    def _on_image(self, key: str, msg: Image) -> None:
        data = bytes(msg.data)
        non_black = bool(data) and any(data)
        with self._lock:
            if non_black:
                self._images[key] = True
        self._film(key, msg, data)

    def _on_clock(self, msg: Any) -> None:
        self._clock_seen = True
        self._sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_joints(self, msg: JointState) -> None:
        found = positions_for_joints(list(msg.name), list(msg.position), JOINT_NAMES)
        if found is not None:
            self._measured = [float(value) for value in found]

    def _now(self) -> float:
        """Gazebo time once /clock is seen, so a slow sim gets a full trial."""
        sim_time = getattr(self, "_sim_time", None)
        return time.monotonic() if sim_time is None else sim_time

    def _home_arm(self) -> str:
        """Drive the arm back to its start pose through teleop_safety.

        Demonstrations start there, and a trial must not inherit the pose the
        last one ended in. Same gate and joint limits as headset teleop.
        """
        if not self._estop_reset.wait_for_service(timeout_sec=5.0):
            return "arm home: /ohho/estop_reset is not available"
        request = self._estop_reset.call_async(Trigger.Request())
        self._wait_until(5.0, request.done)
        if not request.done() or not request.result().success:
            return "arm home: teleop_safety stayed latched"
        if not self._wait_until(5.0, lambda: self._measured is not None):
            return "arm home: /arm/joint_states is silent"
        mode = self._string()
        mode.data = "teleop"
        commanded = list(self._measured)
        started = self._now()
        while self._now() - started < 20.0:
            opened = abs(self._measured[5] - HOME[5]) < 0.05
            if opened and arm_settled(self._measured, HOME):
                return ""
            commanded = list(lead_toward(commanded, self._measured, HOME))
            command = JointState()
            command.name = list(JOINT_NAMES)
            command.position = [float(value) for value in commanded]
            tick = self._now()
            while self._now() - tick < 0.1:
                self._arm_mode_pub.publish(mode)
                self._control_pub.publish(mode)
                self._heartbeat_pub.publish(Empty())
                self._teleop_arm_pub.publish(command)
                self._spin_sleep(0.05)
        return "arm home: not reached in 20 s"


def main(args: list[str] | None = None) -> int:
    """Console entry. Writes a not-run log when isolation or ROS is missing."""
    output_dir = _output_dir_from_argv(args)
    if os.environ.get("OHHO_ARM_HARDWARE"):
        reason = "OHHO_ARM_HARDWARE is set. This eval is simulation only."
        write_not_run_file(output_dir, reason)
        print(reason, file=sys.stderr)
        return 3
    failure = isolation_failure()
    if failure:
        write_not_run_file(output_dir, failure)
        print(failure, file=sys.stderr)
        return 3
    if rclpy is None:
        reason = "not run: rclpy is not installed"
        write_not_run_file(output_dir, reason)
        print(reason, file=sys.stderr)
        return 3
    rclpy.init(args=args)
    node = VlaGazeboEval()
    try:
        code = node.run_eval()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
