# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Task-graph execution for the sim-only mixed mission.

The event shape follows the ohho-os executor: ``subtaskId``, ``status``,
``simulated``, ``timestamp``, optional ``progress`` and ``error``. Each event
also carries ``message``, which is what ``/ohho/mission/events`` publishes.
A failed subtask publishes one replan request and later dependents are skipped.
This module does not import ROS.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
import json
import math
from pathlib import Path
import re
import time
from typing import Any, Callable, Mapping

SCHEMA_ID = "ohho.taskgraph/v1"
BACKENDS = frozenset(
    {
        "nav2",
        "native_nav",
        "vla",
        "rl_nav",
        "aerial_mission",
        "scripted_skill",
        "moveit_arm",
        "perception",
        "wait",
        "ask_human",
    }
)
SOURCES = frozenset({"llm", "manual"})
ID_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_-]{0,63}$")
UNAVAILABLE = "backend unavailable"
TERMINAL = frozenset({"done", "failed", "skipped"})

# action_msgs/GoalStatus. The nav client checks these still match the message.
NAV_SUCCEEDED = 4
NAV_CANCELED = 5
NAV_ABORTED = 6

# One Nav2 leg, in simulation seconds. The GPU runs in docs/evidence/ohh-588/
# passed a 90 s budget. approach-pick still took 137-152 s wall, about 90 s
# of sim time, so a 60 s default skips the pick and the return. 180 s is the
# bare-launch budget. CPU CI passes nav_timeout_s:=25 on its own.
NAV_TIMEOUT_S = 180.0
VLA_TIMEOUT_S = 45.0
READY_TIMEOUT_S = 240.0
HANDBACK_ATTEMPTS = 12

# Apartment geometry the example graph is built from.
# pick table: scripts/eval_pick_place.py TABLE_CENTER and the table SDF.
# desk: omnibot_bringup/worlds/apartment.sdf model "desk".
# approach: the spawn pose vla_gazebo_eval.launch.py uses in front of the table.
PICK_TABLE_XY = (0.20, 1.15)
PICK_TABLE_SIZE = (0.90, 0.55)
DESK_XY = (2.55, 0.40)
EXAMPLE_GRAPH_NAME = "mixed_task_kitchen_pick.json"


class MissionGraphError(ValueError):
    """The task graph is not an ohho.taskgraph/v1 DAG."""


class MissionInterrupted(KeyboardInterrupt):
    """Ctrl-C after the partial record was frozen."""

    def __init__(self, record: "MissionRecord") -> None:
        super().__init__("interrupted")
        self.record = record


class NavGoalError(ValueError):
    """A nav2 subtask has no usable goal. ``reason`` is ``rejected``."""

    def __init__(self, reason: str, message: str) -> None:
        super().__init__(message)
        self.reason = reason


@dataclass(frozen=True)
class NavPose:
    name: str
    x: float
    y: float
    yaw: float
    frame_id: str = "map"


PICK_APPROACH = NavPose(
    "pick_table",
    0.20,
    1.6575,
    -1.5707963267948966,
    "map",
)


@dataclass(frozen=True)
class Outcome:
    ok: bool
    reason: str
    message: str = ""
    detail: dict[str, Any] | None = None

    @property
    def text(self) -> str:
        return self.message or self.reason


@dataclass
class MissionRecord:
    graph: dict[str, Any]
    events: list[dict[str, Any]]
    replans: list[dict[str, Any]]
    subtasks: list[dict[str, Any]]
    vla_summary: dict[str, Any] | None
    final_control_mode: str = ""
    final_policy_enabled: bool | None = None
    handback_attempts: int = 0
    handback_confirmed: bool = False
    notes: str = ""


def example_graph_path() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / EXAMPLE_GRAPH_NAME


def yaw_from_quaternion(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz),
    )


def quaternion_from_yaw(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def planar_distance(ax: float, ay: float, bx: float, by: float) -> float:
    return math.hypot(ax - bx, ay - by)


def distance_to_aabb(
    x: float,
    y: float,
    center: tuple[float, float] = PICK_TABLE_XY,
    size: tuple[float, float] = PICK_TABLE_SIZE,
) -> float:
    """Planar distance from a point to an axis-aligned rectangle."""
    half_x = size[0] / 2.0
    half_y = size[1] / 2.0
    dx = max(abs(x - center[0]) - half_x, 0.0)
    dy = max(abs(y - center[1]) - half_y, 0.0)
    return math.hypot(dx, dy)


def nearest_waypoint(poses: Mapping[str, NavPose], x: float, y: float) -> str:
    if not poses:
        raise ValueError("no waypoints")
    return min(
        poses,
        key=lambda name: (planar_distance(poses[name].x, poses[name].y, x, y), name),
    )


def parse_waypoints_text(text: str, frame_id: str = "map") -> dict[str, NavPose]:
    """Read ``waypoints.yaml`` without PyYAML. The file's shape is fixed."""
    current: dict[str, Any] | None = None
    section: str | None = None
    found: dict[str, dict[str, Any]] = {}
    name_re = re.compile(r"""^\s*-\s+name:\s*(?:"([^"]+)"|'([^']+)'|([^\s#]+))\s*$""")
    for raw in text.splitlines():
        line = raw.split("#", 1)[0].rstrip()
        if not line.strip():
            continue
        named = name_re.match(line)
        if named:
            name = next(group for group in named.groups() if group)
            current = {"name": name}
            found[name] = current
            section = None
            continue
        if current is None:
            continue
        if re.match(r"\s+position:\s*$", line):
            section = "position"
            continue
        if re.match(r"\s+orientation:\s*$", line):
            section = "orientation"
            continue
        item = re.match(r"\s+(x|y|z|w):\s*([-+0-9.eE]+)\s*$", line)
        if item and section:
            current[f"{section}_{item.group(1)}"] = float(item.group(2))
    poses: dict[str, NavPose] = {}
    for name, item in found.items():
        try:
            yaw = yaw_from_quaternion(
                float(item.get("orientation_x", 0.0)),
                float(item.get("orientation_y", 0.0)),
                float(item["orientation_z"]),
                float(item["orientation_w"]),
            )
            poses[name] = NavPose(
                name,
                float(item["position_x"]),
                float(item["position_y"]),
                yaw,
                frame_id,
            )
        except KeyError as missing:
            raise ValueError(f"waypoint {name!r} is missing {missing}") from missing
    if not poses:
        raise ValueError("waypoints.yaml did not contain a waypoint")
    return poses


def load_waypoints_file(path: Path | str) -> dict[str, NavPose]:
    file_path = Path(path)
    return parse_waypoints_text(file_path.read_text(encoding="utf-8"))


def resolve_nav_goal(params: Mapping[str, Any], poses: Mapping[str, NavPose]) -> NavPose:
    """Named waypoint, or an explicit map pose (``x``, ``y``, optional ``yaw``)."""
    if not isinstance(params, Mapping):
        raise NavGoalError("rejected", "rejected: nav2 params must be an object")
    name = params.get("waypoint")
    if isinstance(name, str) and name.strip():
        key = name.strip()
        pose = poses.get(key)
        if pose is None:
            known = ", ".join(sorted(poses)) or "(none)"
            raise NavGoalError("rejected", f"rejected: unknown waypoint {key!r}; known: {known}")
        return pose
    if "x" in params and "y" in params:
        try:
            x = float(params["x"])
            y = float(params["y"])
            yaw = float(params.get("yaw", 0.0))
        except (TypeError, ValueError) as exc:
            raise NavGoalError("rejected", "rejected: nav2 pose is not numeric") from exc
        if not all(math.isfinite(value) for value in (x, y, yaw)):
            raise NavGoalError("rejected", "rejected: nav2 pose is not finite")
        label = params.get("label")
        frame = params.get("frame_id")
        return NavPose(
            label if isinstance(label, str) and label else "pose",
            x,
            y,
            yaw,
            frame if isinstance(frame, str) and frame else "map",
        )
    raise NavGoalError("rejected", "rejected: nav2 subtask needs waypoint or x and y")


def classify_nav(
    *,
    accepted: bool | None,
    timed_out: bool,
    status: int | None,
) -> str:
    """Short reason: ``succeeded``, ``aborted``, ``timeout``, or ``rejected``."""
    if timed_out:
        return "timeout"
    if accepted is False:
        return "rejected"
    if status == NAV_SUCCEEDED:
        return "succeeded"
    if status in (NAV_ABORTED, NAV_CANCELED):
        return "aborted"
    if status is None:
        return "timeout"
    return "aborted"


def should_retry_nav_abort(
    *,
    status: int | None,
    moved_m: float | None,
    retries_used: int,
) -> bool:
    """One retry when Nav2 aborts before the base has moved 5 cm.

    Same rule as ``nav_goal_policy.should_retry_abort``.
    """
    if retries_used >= 1 or status != NAV_ABORTED:
        return False
    if moved_m is None or not math.isfinite(moved_m):
        return False
    return moved_m < 0.05


def vla_outcome(
    *,
    in_bin: bool | None,
    pose_error: str,
    task: str,
    cube: Any,
    bin_pose: Any,
    guard_trips: Mapping[str, int] | None = None,
    latency_ms: Mapping[str, float] | None = None,
    policy_commands_seen: int = 0,
    policy_commands_forwarded: int = 0,
) -> Outcome:
    """Score one VLA window. Success is only ``cube_in_bin``."""
    detail: dict[str, Any] = {
        "task": task,
        "cube_xyz": _xyz(cube),
        "bin_xyz": _xyz(bin_pose),
        "guard_trips": dict(guard_trips) if guard_trips is not None else None,
        "latency_ms": dict(latency_ms) if latency_ms else None,
        "policy_commands_seen": int(policy_commands_seen),
        "policy_commands_forwarded": int(policy_commands_forwarded),
    }
    if in_bin is True:
        detail["outcome"] = "cube in bin"
        return Outcome(True, "cube in bin", "cube in bin", detail)
    if detail["cube_xyz"] is None or detail["bin_xyz"] is None:
        message = pose_error.strip() or "pose_unread"
        if not message.startswith("pose_unread"):
            message = "pose_unread: " + message
        detail["outcome"] = "pose_unread"
        return Outcome(False, "pose_unread", message, detail)
    detail["outcome"] = "timeout"
    return Outcome(False, "timeout", "timeout: cube was not in the bin", detail)


def _xyz(value: Any) -> list[float] | None:
    if not isinstance(value, (list, tuple)) or len(value) < 3:
        return None
    numbers: list[float] = []
    for item in list(value)[:3]:
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            return None
        if not math.isfinite(float(item)):
            return None
        numbers.append(round(float(item), 6))
    return numbers


def _progress_ok(value: Any) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    return math.isfinite(float(value)) and 0.0 <= float(value) <= 1.0


def _event(
    subtask_id: str,
    status: str,
    message: str,
    timestamp: float,
    progress: float | None = None,
) -> dict[str, Any]:
    body: dict[str, Any] = {
        "subtaskId": subtask_id,
        "status": status,
        "simulated": True,
        "timestamp": float(timestamp),
        "message": message,
    }
    if progress is not None:
        body["progress"] = round(float(progress), 4)
    if status in ("failed", "skipped"):
        body["error"] = message
    return body


def _is_jsonish(value: Any) -> bool:
    if value is None or isinstance(value, (bool, str)):
        return True
    if isinstance(value, (int, float)):
        return math.isfinite(float(value))
    if isinstance(value, list):
        return all(_is_jsonish(item) for item in value)
    if isinstance(value, dict):
        return all(isinstance(key, str) and _is_jsonish(item) for key, item in value.items())
    return False


def load_graph(source: dict[str, Any] | str | Path) -> dict[str, Any]:
    if isinstance(source, dict):
        return source
    path = Path(source)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        raise MissionGraphError(f"Invalid JSON in task graph {path.name}: {exc}") from exc
    if not isinstance(data, dict):
        raise MissionGraphError("Task graph root must be an object")
    return data


def _require_exact_keys(value: Mapping[str, Any], required: set[str], label: str) -> None:
    missing = required - set(value)
    extra = set(value) - required
    if missing:
        raise MissionGraphError(f"{label} missing required property: {sorted(missing)}")
    if extra:
        raise MissionGraphError(f"{label} contains unexpected properties: {sorted(extra)}")


def _check_subtask(task: Any, index: int) -> dict[str, Any]:
    if not isinstance(task, dict):
        raise MissionGraphError(f"Subtask at index {index} must be an object")
    _require_exact_keys(
        task,
        {"id", "depends_on", "backend", "params", "preconditions", "success_check"},
        f"Subtask at index {index}",
    )
    task_id = task["id"]
    if not isinstance(task_id, str) or not ID_RE.match(task_id):
        raise MissionGraphError(f"Subtask at index {index} has invalid id: {task_id!r}")
    deps = task["depends_on"]
    if not isinstance(deps, list) or len(deps) > 99:
        raise MissionGraphError(f"Subtask {task_id!r} has invalid depends_on")
    seen: set[str] = set()
    for dep in deps:
        if not isinstance(dep, str) or not ID_RE.match(dep) or dep in seen:
            raise MissionGraphError(f"Subtask {task_id!r} has invalid dependency: {dep!r}")
        seen.add(dep)
    backend = task["backend"]
    if not isinstance(backend, str) or backend not in BACKENDS:
        raise MissionGraphError(f"Subtask {task_id!r} has unsupported backend: {backend!r}")
    params = task["params"]
    if not isinstance(params, dict) or not _is_jsonish(params):
        raise MissionGraphError(f"Subtask {task_id!r} params must be a JSON object")
    preconditions = task["preconditions"]
    if not isinstance(preconditions, list) or len(preconditions) > 32:
        raise MissionGraphError(f"Subtask {task_id!r} preconditions must be a list")
    for item in preconditions:
        if not isinstance(item, str) or not 1 <= len(item) <= 500:
            raise MissionGraphError(f"Subtask {task_id!r} has an invalid precondition")
    check = task["success_check"]
    if not isinstance(check, str) or not 1 <= len(check) <= 1000:
        raise MissionGraphError(f"Subtask {task_id!r} success_check must be a string")
    return task


def build_execution_order(subtasks: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """Stable topological order. Ready nodes keep their graph order."""
    by_id: dict[str, dict[str, Any]] = {}
    for task in subtasks:
        task_id = task["id"]
        if task_id in by_id:
            raise MissionGraphError(f'Task graph contains duplicate subtask "{task_id}"')
        by_id[task_id] = task
    indegree = {task["id"]: len(task["depends_on"]) for task in subtasks}
    dependents: dict[str, list[str]] = {}
    for task in subtasks:
        for dep in task["depends_on"]:
            if dep not in by_id:
                raise MissionGraphError(
                    f'Subtask "{task["id"]}" depends on unknown subtask "{dep}"'
                )
            dependents.setdefault(dep, []).append(task["id"])
    ready = [task["id"] for task in subtasks if indegree[task["id"]] == 0]
    ordered: list[dict[str, Any]] = []
    while ready:
        task_id = ready.pop(0)
        ordered.append(by_id[task_id])
        for child in dependents.get(task_id, []):
            indegree[child] -= 1
            if indegree[child] == 0:
                ready.append(child)
    if len(ordered) != len(subtasks):
        raise MissionGraphError("Task graph contains a dependency cycle")
    return ordered


def validate_graph(data: dict[str, Any]) -> list[dict[str, Any]]:
    if not isinstance(data, dict):
        raise MissionGraphError("Task graph root must be an object")
    _require_exact_keys(data, {"schema", "subtasks", "router", "source"}, "Task graph root")
    if data.get("schema") != SCHEMA_ID:
        raise MissionGraphError(
            f"Invalid schema: expected {SCHEMA_ID!r}, got {data.get('schema')!r}"
        )
    if data.get("source") not in SOURCES:
        raise MissionGraphError(f"Invalid source: {data.get('source')!r}")
    router = data["router"]
    if not isinstance(router, dict):
        raise MissionGraphError("Task graph router must be an object")
    _require_exact_keys(router, {"reason", "confidence"}, "Router")
    reason = router["reason"]
    if not isinstance(reason, str) or not 1 <= len(reason) <= 2000:
        raise MissionGraphError("Router reason must be 1 to 2000 characters")
    confidence = router["confidence"]
    if (
        isinstance(confidence, bool)
        or not isinstance(confidence, (int, float))
        or not math.isfinite(float(confidence))
        or not 0.0 <= float(confidence) <= 1.0
    ):
        raise MissionGraphError("Router confidence must be a number from 0 to 1")
    subtasks = data["subtasks"]
    if not isinstance(subtasks, list) or not 1 <= len(subtasks) <= 100:
        raise MissionGraphError("Task graph must contain 1 to 100 subtasks")
    checked = [_check_subtask(task, index) for index, task in enumerate(subtasks)]
    return build_execution_order(checked)


def _blank_row(task: Mapping[str, Any]) -> dict[str, Any]:
    return {
        "id": task["id"],
        "backend": task["backend"],
        "status": "not_run",
        "reason": "",
        "message": "",
        "duration_s": None,
    }


def _public_row(row: Mapping[str, Any], detail: Mapping[str, Any] | None) -> dict[str, Any]:
    public = {key: value for key, value in row.items() if not str(key).startswith("_")}
    if not isinstance(detail, Mapping):
        return public
    for key in ("goal_x", "goal_y", "goal_yaw"):
        value = detail.get(key)
        if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
            public[key] = round(float(value), 4)
    status = detail.get("nav2_status")
    if isinstance(status, int) and not isinstance(status, bool):
        public["nav2_status"] = status
    return public


def _summary_from(row: Mapping[str, Any], detail: Mapping[str, Any] | None) -> dict[str, Any]:
    info = dict(detail or {})
    trips = info.get("guard_trips")
    guard = None
    if isinstance(trips, Mapping):
        black = int(trips.get("black_frame", 0))
        stale = int(trips.get("stale_inference", 0))
        guard = {"black_frame": black, "stale_inference": stale, "total": black + stale}
    latency = info.get("latency_ms")
    if not isinstance(latency, Mapping) or not latency:
        latency = None
    return {
        "task": str(info.get("task") or row["id"]),
        "outcome": str(info.get("outcome") or row["reason"]),
        "success": row["status"] == "done",
        "duration_s": row["duration_s"],
        "cube_xyz": _xyz(info.get("cube_xyz")),
        "bin_xyz": _xyz(info.get("bin_xyz")),
        "scorer": "cube_in_bin",
        "guard_trips": guard,
        "latency_ms": dict(latency) if latency else None,
        "policy_commands_seen": int(info.get("policy_commands_seen", 0)),
        "policy_commands_forwarded": int(info.get("policy_commands_forwarded", 0)),
    }


def refusal_record(graph: dict[str, Any] | None, reason: str) -> MissionRecord:
    """A session that stopped before any subtask ran."""
    data = graph if isinstance(graph, dict) else {}
    rows = []
    for task in data.get("subtasks") or []:
        if isinstance(task, dict) and isinstance(task.get("id"), str):
            row = _blank_row(task)
            row["reason"] = reason
            row["message"] = reason
            rows.append(row)
    return MissionRecord(
        graph=data,
        events=[],
        replans=[],
        subtasks=rows,
        vla_summary=None,
        notes=reason,
    )


def execute_graph(
    graph: dict[str, Any] | str | Path,
    executors: Mapping[str, Callable[..., Outcome]],
    *,
    on_event: Callable[[dict[str, Any]], None] | None = None,
    on_replan: Callable[[dict[str, Any]], None] | None = None,
    monotonic: Callable[[], float] | None = None,
    now: Callable[[], float] | None = None,
) -> MissionRecord:
    """Run ``graph``. Unknown backends fail with ``backend unavailable``.

    ``executors`` maps a backend name to ``(subtask, on_progress) -> Outcome``.
    ``KeyboardInterrupt`` becomes :class:`MissionInterrupted` carrying the
    partial record. Other executor exceptions fail that subtask.
    """
    clock = monotonic or time.monotonic
    stamp = now or time.time
    data = load_graph(graph)
    ordered = validate_graph(data)
    events: list[dict[str, Any]] = []
    replans: list[dict[str, Any]] = []
    rows = {task["id"]: _blank_row(task) for task in data["subtasks"]}
    details: dict[str, dict[str, Any]] = {}
    statuses = {task["id"]: "queued" for task in data["subtasks"]}

    def emit(event: dict[str, Any]) -> None:
        events.append(event)
        if on_event is not None:
            on_event(event)

    def fail(task_id: str, reason: str, message: str, duration: float | None, detail: dict | None) -> None:
        statuses[task_id] = "failed"
        rows[task_id] = _public_row(
            {
                "id": task_id,
                "backend": rows[task_id]["backend"],
                "status": "failed",
                "reason": reason,
                "message": message,
                "duration_s": duration,
            },
            detail,
        )
        if detail:
            details[task_id] = dict(detail)
        emit(_event(task_id, "failed", message, stamp()))
        replan = {"type": "replan_request", "failedSubtaskId": task_id, "reason": message}
        replans.append(replan)
        if on_replan is not None:
            on_replan(replan)

    for task in data["subtasks"]:
        emit(_event(task["id"], "queued", "", stamp()))

    def snapshot() -> MissionRecord:
        summary = None
        for task in data["subtasks"]:
            row = rows[task["id"]]
            if row["backend"] == "vla" and row["status"] in ("done", "failed"):
                summary = _summary_from(row, details.get(task["id"]))
        return MissionRecord(
            graph=data,
            events=list(events),
            replans=list(replans),
            subtasks=[dict(rows[task["id"]]) for task in data["subtasks"]],
            vla_summary=summary,
        )

    current: str | None = None
    started_at: float | None = None
    try:
        for task in ordered:
            task_id = task["id"]
            blocked = next(
                (dep for dep in task["depends_on"] if statuses.get(dep) in ("failed", "skipped")),
                None,
            )
            if blocked is not None:
                message = f'Dependency "{blocked}" did not complete'
                statuses[task_id] = "skipped"
                rows[task_id] = {
                    "id": task_id,
                    "backend": task["backend"],
                    "status": "skipped",
                    "reason": message,
                    "message": message,
                    "duration_s": None,
                }
                emit(_event(task_id, "skipped", message, stamp()))
                continue
            emit(_event(task_id, "running", "", stamp(), progress=0.0))
            statuses[task_id] = "running"
            current = task_id
            started_at = clock()
            started = started_at
            executor = executors.get(task["backend"])
            if executor is None:
                outcome = Outcome(False, UNAVAILABLE, UNAVAILABLE, {})
            else:
                def _on_progress(value: float, subtask_id: str = task_id) -> None:
                    if _progress_ok(value):
                        emit(_event(subtask_id, "running", "", stamp(), progress=float(value)))

                try:
                    outcome = executor(task, _on_progress)
                except Exception as exc:
                    outcome = Outcome(False, "failed", f"{type(exc).__name__}: {exc}", {})
            if not isinstance(outcome, Outcome):
                outcome = Outcome(False, "failed", "executor returned no outcome", {})
            duration = round(max(0.0, clock() - started), 3)
            current = None
            started_at = None
            if outcome.ok:
                statuses[task_id] = "done"
                rows[task_id] = _public_row(
                    {
                        "id": task_id,
                        "backend": task["backend"],
                        "status": "done",
                        "reason": outcome.reason,
                        "message": outcome.text,
                        "duration_s": duration,
                    },
                    outcome.detail,
                )
                if outcome.detail:
                    details[task_id] = dict(outcome.detail)
                emit(_event(task_id, "done", outcome.text, stamp(), progress=1.0))
            else:
                fail(task_id, outcome.reason, outcome.text, duration, outcome.detail)
    except KeyboardInterrupt as exc:
        if current is not None and statuses.get(current) == "running":
            elapsed = 0.0 if started_at is None else max(0.0, clock() - started_at)
            fail(current, "interrupted", "interrupted", round(elapsed, 3), None)
        for task in data["subtasks"]:
            if statuses.get(task["id"]) == "queued":
                message = "interrupted"
                statuses[task["id"]] = "skipped"
                rows[task["id"]] = {
                    "id": task["id"],
                    "backend": task["backend"],
                    "status": "skipped",
                    "reason": message,
                    "message": message,
                    "duration_s": None,
                }
                emit(_event(task["id"], "skipped", message, stamp()))
        interrupted = MissionInterrupted(snapshot())
        if exc is not interrupted:
            interrupted.__cause__ = None
        raise interrupted
    return snapshot()


def return_control_to_teleop(
    publish: Callable[[], None],
    observe: Callable[[], tuple[str, bool | None]],
    *,
    attempts: int = HANDBACK_ATTEMPTS,
) -> tuple[str, bool | None, int]:
    """Publish the stop sequence until teleop is confirmed, or attempts run out."""
    if attempts < 1:
        raise ValueError("handback attempts must be >= 1")
    mode = ""
    enabled: bool | None = None
    used = 0
    for used in range(1, attempts + 1):
        publish()
        mode, enabled = observe()
        if mode == "teleop" and enabled is False:
            return mode, enabled, used
    return mode, enabled, used


def run_and_restore(
    graph: dict[str, Any] | str | Path,
    executors: Mapping[str, Callable[..., Outcome]],
    publish: Callable[[], None],
    observe: Callable[[], tuple[str, bool | None]],
    *,
    attempts: int = HANDBACK_ATTEMPTS,
    on_event: Callable[[dict[str, Any]], None] | None = None,
    on_replan: Callable[[dict[str, Any]], None] | None = None,
    holder: dict[str, Any] | None = None,
) -> MissionRecord:
    """Run the graph and hand control back on every exit, including failure."""
    record: MissionRecord | None = None
    error: BaseException | None = None
    try:
        record = execute_graph(graph, executors, on_event=on_event, on_replan=on_replan)
    except MissionInterrupted as exc:
        record = exc.record
        error = exc
    except Exception as exc:
        error = exc
        if record is None:
            loaded: dict[str, Any] = {}
            if isinstance(graph, dict):
                loaded = graph
            record = refusal_record(loaded, f"{type(exc).__name__}: {exc}")
    finally:
        mode, enabled, used = return_control_to_teleop(publish, observe, attempts=attempts)
        if record is None:
            record = refusal_record(graph if isinstance(graph, dict) else {}, "")
        record = replace(
            record,
            final_control_mode=mode or "",
            final_policy_enabled=enabled,
            handback_attempts=used,
            handback_confirmed=mode == "teleop" and enabled is False,
        )
        if holder is not None:
            holder["record"] = record
    if isinstance(error, MissionInterrupted):
        error.record = record
    if error is not None:
        raise error
    return record
