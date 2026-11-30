# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""JSON and Markdown run log for one sim mixed-task dispatch."""

from __future__ import annotations

import json
import math
from pathlib import Path
import re
from typing import Any, Mapping, Sequence

from omnibot_lerobot.sim_mission_runner import MissionRecord

SCHEMA_NAME = "sim_mission_run.v1.json"
SCHEMA_VERSION = "sim_mission_run.v1"
ISSUE = "OHH-588"
_USER_PATH = re.compile(
    r"(?:/Users/|C:/Users/|/home/)(?!user(?:/|$|\s))[^/\s]+"
)


def public_text(text: str) -> str:
    """Drop home-directory fragments so a committed log stays impersonal."""
    cleaned = str(text).replace("\\", "/")
    cleaned = re.sub(r"/home/[^/\s]+", "/home/user", cleaned)
    cleaned = re.sub(r"/Users/[^/\s]+", "/Users/user", cleaned)
    cleaned = re.sub(r"C:/Users/[^/\s]+", "C:/Users/user", cleaned)
    return cleaned


def _private_text(value: Any) -> bool:
    if isinstance(value, str):
        return _USER_PATH.search(value) is not None
    if isinstance(value, list):
        return any(_private_text(item) for item in value)
    if isinstance(value, dict):
        return any(_private_text(item) for item in value.values())
    return False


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


def _resolve_ref(root: Mapping[str, Any], ref: str) -> Mapping[str, Any]:
    if not ref.startswith("#/"):
        raise KeyError(ref)
    target: Any = root
    for part in ref[2:].split("/"):
        target = target[part]
    if not isinstance(target, Mapping):
        raise KeyError(ref)
    return target


def _validate_schema(
    instance: Any,
    schema: Mapping[str, Any],
    path: str = "$",
    root: Mapping[str, Any] | None = None,
) -> list[str]:
    """Subset of JSON Schema used by ``sim_mission_run.v1``, including local ``$ref``."""
    document = schema if root is None else root
    if "$ref" in schema:
        try:
            target = _resolve_ref(document, str(schema["$ref"]))
        except (KeyError, TypeError):
            return [f"{path} has an unknown schema ref"]
        return _validate_schema(instance, target, path, document)
    if "oneOf" in schema:
        matched = 0
        for option in schema["oneOf"]:
            if not _validate_schema(instance, option, path, document):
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
        if "maximum" in schema and instance > schema["maximum"]:
            errors.append(f"{path} is above {schema['maximum']}")
        if not math.isfinite(float(instance)):
            errors.append(f"{path} is not finite")
    if isinstance(instance, list):
        item_schema = schema.get("items")
        if item_schema is not None:
            for index, item in enumerate(instance):
                errors.extend(_validate_schema(item, item_schema, f"{path}[{index}]", document))
        if "minItems" in schema and len(instance) < int(schema["minItems"]):
            errors.append(f"{path} is too short")
        if "maxItems" in schema and len(instance) > int(schema["maxItems"]):
            errors.append(f"{path} is too long")
    if isinstance(instance, dict):
        properties = schema.get("properties", {})
        for key in schema.get("required", []):
            if key not in instance:
                errors.append(f"{path}.{key} is required")
        if schema.get("additionalProperties") is False:
            for key in instance:
                if key not in properties:
                    errors.append(f"{path}.{key} is not allowed")
        for key, value in instance.items():
            if key in properties:
                errors.extend(_validate_schema(value, properties[key], f"{path}.{key}", document))
    return errors


def _default_notes(record: MissionRecord) -> str:
    parts = [
        f"{row['id']} {row['status']}" + (f" ({row['reason']})" if row.get("reason") else "")
        for row in record.subtasks
    ]
    if record.replans:
        parts.append("replan requested for " + record.replans[0]["failedSubtaskId"])
    if record.final_control_mode:
        parts.append(f"final control {record.final_control_mode}")
    return "; ".join(parts) if parts else "no subtasks"


def _clean_copy(value: Any) -> Any:
    if isinstance(value, str):
        return public_text(value)
    if isinstance(value, list):
        return [_clean_copy(item) for item in value]
    if isinstance(value, dict):
        return {key: _clean_copy(item) for key, item in value.items()}
    return value


def make_mission_document(
    record: MissionRecord,
    *,
    git_sha_value: str,
    timestamp_utc: str,
    world: str,
    model_type: str,
    checkpoint: str,
    device: str,
    budgets_s: Mapping[str, float],
    gpu_name: str | None = None,
    torch_version: str | None = None,
    lerobot_version: str | None = None,
    notes: str | None = None,
) -> dict[str, Any]:
    """Build a log from measured record fields. ``sim_only`` is always true."""
    text = public_text((notes if notes is not None else record.notes) or _default_notes(record))
    summary = None if record.vla_summary is None else _clean_copy(record.vla_summary)
    return {
        "schema_version": SCHEMA_VERSION,
        "issue": ISSUE,
        "sim_only": True,
        "git_sha": git_sha_value,
        "timestamp_utc": timestamp_utc,
        "world": world,
        "model_type": model_type,
        "checkpoint": checkpoint,
        "device": device,
        "gpu_name": gpu_name,
        "torch_version": torch_version,
        "lerobot_version": lerobot_version,
        "budgets_s": {
            "nav": float(budgets_s["nav"]),
            "vla": float(budgets_s["vla"]),
            "ready": float(budgets_s["ready"]),
        },
        "graph": _clean_copy(record.graph),
        "subtasks": [_clean_copy(row) for row in record.subtasks],
        "vla_summary": summary,
        "replan_events": [_clean_copy(item) for item in record.replans],
        "events": [_clean_copy(item) for item in record.events],
        "final_control_mode": record.final_control_mode,
        "final_policy_enabled": record.final_policy_enabled,
        "handback_attempts": int(record.handback_attempts),
        "handback_confirmed": bool(record.handback_confirmed),
        "notes": text,
    }


def semantic_errors(document: Mapping[str, Any]) -> list[str]:
    """Rules the schema cannot express. Scores stay empty unless measured."""
    errors: list[str] = []
    if document.get("sim_only") is not True:
        errors.append("sim_only must be true")
    notes = str(document.get("notes") or "")
    if _USER_PATH.search(notes) or _private_text(document):
        errors.append("log contains a home-directory path")
    subtasks = document.get("subtasks")
    events = document.get("events")
    replans = document.get("replan_events")
    if not isinstance(subtasks, list) or not isinstance(events, list) or not isinstance(replans, list):
        return errors
    failed_ids = [row.get("id") for row in subtasks if isinstance(row, dict) and row.get("status") == "failed"]
    replan_ids = [item.get("failedSubtaskId") for item in replans if isinstance(item, dict)]
    if failed_ids != replan_ids:
        errors.append("replan_events must match failed subtasks in order")
    for row, replan in zip(
        [row for row in subtasks if isinstance(row, dict) and row.get("status") == "failed"],
        [item for item in replans if isinstance(item, dict)],
    ):
        if replan.get("reason") != row.get("message"):
            errors.append(f"replan reason for {row.get('id')} must match the subtask message")
    ran_vla = [
        row
        for row in subtasks
        if isinstance(row, dict) and row.get("backend") == "vla" and row.get("status") in ("done", "failed")
    ]
    summary = document.get("vla_summary")
    if ran_vla and summary is None:
        errors.append("vla_summary is required when a vla subtask ran")
    if not ran_vla and summary is not None:
        errors.append("vla_summary must be null when no vla subtask ran")
    if ran_vla and isinstance(summary, dict):
        row = ran_vla[-1]
        if bool(summary.get("success")) != (row.get("status") == "done"):
            errors.append("vla_summary.success must match the vla subtask status")
        if summary.get("success") is True and summary.get("outcome") != "cube in bin":
            errors.append("a successful vla summary must say cube in bin")
        if summary.get("scorer") != "cube_in_bin":
            errors.append("vla_summary.scorer must be cube_in_bin")
        if summary.get("duration_s") != row.get("duration_s"):
            errors.append("vla_summary.duration_s must match the vla subtask")
        guard = summary.get("guard_trips")
        if isinstance(guard, dict) and "total" in guard:
            parts = int(guard.get("black_frame", 0)) + int(guard.get("stale_inference", 0))
            if int(guard["total"]) != parts:
                errors.append("guard_trips.total must equal black_frame + stale_inference")
    known = {row.get("id") for row in subtasks if isinstance(row, dict)}
    all_not_run = bool(subtasks) and all(
        isinstance(row, dict) and row.get("status") == "not_run" for row in subtasks
    )
    if all_not_run and (events or replans):
        errors.append("a refused run must not invent events or replans")
    confirmed = document.get("handback_confirmed") is True
    mode_ok = document.get("final_control_mode") == "teleop" and document.get("final_policy_enabled") is False
    if confirmed != mode_ok:
        errors.append("handback_confirmed must match teleop with the policy disabled")
    ran = False
    for row in subtasks:
        if not isinstance(row, dict):
            continue
        status = row.get("status")
        duration = row.get("duration_s")
        if status in ("done", "failed"):
            ran = True
            if isinstance(duration, bool) or not isinstance(duration, (int, float)):
                errors.append(f"{row.get('id')} duration_s must be measured")
        elif status in ("skipped", "not_run"):
            if duration is not None:
                errors.append(f"{row.get('id')} must not invent a duration")
        if status != "not_run" and not str(row.get("reason") or ""):
            errors.append(f"{row.get('id')} is missing a reason")
        if status == "not_run":
            continue
        mine = [event for event in events if isinstance(event, dict) and event.get("subtaskId") == row.get("id")]
        if not mine or mine[0].get("status") != "queued":
            errors.append(f"{row.get('id')} must start with a queued event")
        terminal = [event for event in mine if event.get("status") in ("done", "failed", "skipped")]
        if not terminal or terminal[-1].get("status") != status:
            errors.append(f"{row.get('id')} event status must match the subtask")
        elif terminal[-1].get("message") != row.get("message"):
            errors.append(f"{row.get('id')} event message must match the subtask")
    if ran and int(document.get("handback_attempts") or 0) < 1:
        errors.append("a run that executed a subtask must attempt the teleop handback")
    for event in events:
        if not isinstance(event, dict):
            continue
        if event.get("subtaskId") not in known:
            errors.append("event subtaskId is not in the graph")
        if event.get("simulated") is not True:
            errors.append("event simulated must be true")
        if event.get("status") in ("failed", "skipped") and event.get("error") != event.get("message"):
            errors.append("failed and skipped events must copy message into error")
    return errors


def validate_mission_log(
    document: Mapping[str, Any],
    schema: Mapping[str, Any] | None = None,
) -> list[str]:
    """Return schema and semantic errors. An empty list means the log is valid."""
    spec = load_schema() if schema is None else schema
    errors = _validate_schema(document, spec)
    if not errors:
        errors.extend(semantic_errors(document))
    return errors


def render_markdown(document: Mapping[str, Any]) -> str:
    """Human summary. Numbers come from the JSON document."""
    lines = [
        f"# {document.get('issue')} sim mixed task",
        "",
        f"- Sim only: {document.get('sim_only')}",
        f"- World: {document.get('world')}",
        f"- Model: {document.get('model_type')}",
        f"- Checkpoint: {document.get('checkpoint')}",
        f"- Device: {document.get('device')}",
        f"- GPU: {document.get('gpu_name')}",
        f"- Torch: {document.get('torch_version')}",
        f"- LeRobot: {document.get('lerobot_version')}",
        f"- Budgets (nav / vla / ready s): {document.get('budgets_s')}",
        f"- Final control mode: {document.get('final_control_mode')}",
        f"- Final policy enabled: {document.get('final_policy_enabled')}",
        f"- Handback confirmed: {document.get('handback_confirmed')}",
        f"- Handback attempts: {document.get('handback_attempts')}",
        f"- Git: {document.get('git_sha')}",
        f"- Timestamp UTC: {document.get('timestamp_utc')}",
        "",
        "## Subtasks",
        "",
        "| Id | Backend | Status | Reason | Duration (s) |",
        "| --- | --- | --- | --- | --- |",
    ]
    for row in document.get("subtasks") or []:
        lines.append(
            f"| {row.get('id')} | {row.get('backend')} | {row.get('status')} | "
            f"{row.get('reason')} | {row.get('duration_s')} |"
        )
    summary = document.get("vla_summary") or {}
    lines.extend(
        [
            "",
            "## VLA",
            "",
            f"- Outcome: {summary.get('outcome') if summary else 'not run'}",
            f"- Success: {summary.get('success') if summary else 'not run'}",
            f"- Scorer: {summary.get('scorer') if summary else 'not run'}",
            f"- Cube: {summary.get('cube_xyz') if summary else 'not measured'}",
            f"- Bin: {summary.get('bin_xyz') if summary else 'not measured'}",
            "",
            "## Replan",
            "",
        ]
    )
    replans = document.get("replan_events") or []
    if not replans:
        lines.append("No replan request.")
    for item in replans:
        lines.append(
            f"- {item.get('type')} {item.get('failedSubtaskId')}: {item.get('reason')}"
        )
    lines.extend(["", "## Notes", "", str(document.get("notes") or ""), ""])
    return "\n".join(lines)


def render_results_table(documents: Sequence[Mapping[str, Any]]) -> str:
    """One row per run log, for ``docs/sim-mixed-task.md``."""
    lines = [
        "| Run | Device | Subtasks | Replan | Final mode | Policy enabled | VLA outcome | Timestamp |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for index, document in enumerate(documents, start=1):
        parts = [
            f"{row.get('id')} {row.get('status')}"
            for row in document.get("subtasks") or []
        ]
        summary = document.get("vla_summary") or {}
        outcome = "not run" if not summary else summary.get("outcome")
        replans = document.get("replan_events") or []
        replan = "no" if not replans else str(replans[0].get("failedSubtaskId"))
        lines.append(
            f"| {index} | {document.get('device')} | {'; '.join(parts)} | {replan} | "
            f"{document.get('final_control_mode')} | {document.get('final_policy_enabled')} | "
            f"{outcome} | {document.get('timestamp_utc')} |"
        )
    return "\n".join(lines)


def write_mission_logs(directory: Path | str, document: Mapping[str, Any]) -> tuple[Path, Path]:
    """Validate, then write JSON and Markdown. Refuses an invalid document."""
    errors = validate_mission_log(document)
    if errors:
        raise ValueError("mission log is invalid: " + "; ".join(errors))
    folder = Path(directory)
    folder.mkdir(parents=True, exist_ok=True)
    json_path = folder / "sim_mission_run.json"
    md_path = folder / "sim_mission_run.md"
    json_path.write_text(
        json.dumps(document, indent=2, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    md_path.write_text(render_markdown(document), encoding="utf-8")
    return json_path, md_path
