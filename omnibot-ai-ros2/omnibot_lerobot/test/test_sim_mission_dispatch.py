# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Task-graph order, replan, teleop handback, and the mission log. No ROS."""

from __future__ import annotations

import ast
import json
from pathlib import Path
import re
import sys

import pytest

_PKG_DIR = Path(__file__).resolve().parents[1]
_REPO = _PKG_DIR.parents[1]
if str(_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_PKG_DIR))

from omnibot_lerobot.sim_mission_log import (  # noqa: E402
    make_mission_document,
    validate_mission_log,
    write_mission_logs,
)
from omnibot_lerobot.sim_mission_runner import (  # noqa: E402
    DESK_XY,
    NAV_TIMEOUT_S,
    PICK_APPROACH,
    PICK_TABLE_XY,
    MissionGraphError,
    NavGoalError,
    Outcome,
    classify_nav,
    distance_to_aabb,
    example_graph_path,
    execute_graph,
    load_graph,
    load_waypoints_file,
    nearest_waypoint,
    resolve_nav_goal,
    return_control_to_teleop,
    run_and_restore,
    should_retry_nav_abort,
    validate_graph,
    vla_outcome,
)

_WAYPOINTS = _REPO / "omnibot-ros2" / "omnibot_navigation" / "config" / "waypoints.yaml"


def _subtask(task_id: str, backend: str, depends_on: list[str], params: dict | None = None) -> dict:
    return {
        "id": task_id,
        "depends_on": depends_on,
        "backend": backend,
        "params": {} if params is None else params,
        "preconditions": ["The sim is up."],
        "success_check": "The subtask reports done.",
    }


def _graph(*tasks: dict) -> dict:
    return {
        "schema": "ohho.taskgraph/v1",
        "subtasks": list(tasks),
        "router": {"reason": "Unit test graph.", "confidence": 1},
        "source": "manual",
    }


def _chain(backends: list[str]) -> dict:
    tasks = []
    previous: list[str] = []
    for index, backend in enumerate(backends):
        task_id = f"step{index}"
        tasks.append(_subtask(task_id, backend, list(previous)))
        previous = [task_id]
    return _graph(*tasks)


def _ok(reason: str = "succeeded") -> Outcome:
    return Outcome(True, reason, reason, {})


def _handback():
    calls = []

    def publish() -> None:
        calls.append("stop")

    def observe():
        return "teleop", False

    return calls, publish, observe


def _document(record, notes: str | None = None):
    return make_mission_document(
        record,
        git_sha_value="abc1234",
        timestamp_utc="2026-11-30T00:00:00Z",
        world="apartment",
        model_type="reference_linear",
        checkpoint="reference_linear",
        device="cpu",
        budgets_s={"nav": 25.0, "vla": 8.0, "ready": 240.0},
        notes=notes,
    )


def test_example_graph_orders_kitchen_then_pick_then_desk():
    graph = load_graph(example_graph_path())
    ordered = validate_graph(graph)
    assert [task["id"] for task in ordered] == [
        "go-kitchen",
        "approach-pick",
        "pick-cube",
        "return-bench",
    ]
    poses = load_waypoints_file(_WAYPOINTS)
    assert nearest_waypoint(poses, *DESK_XY) == "desk"
    kitchen = poses["kitchen"]
    assert distance_to_aabb(kitchen.x, kitchen.y, PICK_TABLE_XY) > 1.5
    assert distance_to_aabb(PICK_APPROACH.x, PICK_APPROACH.y, PICK_TABLE_XY) < 0.5
    approach = resolve_nav_goal(graph["subtasks"][1]["params"], poses)
    assert approach.name == PICK_APPROACH.name
    assert approach.x == pytest.approx(PICK_APPROACH.x)
    assert approach.y == pytest.approx(PICK_APPROACH.y)
    assert approach.yaw == pytest.approx(PICK_APPROACH.yaw)
    assert graph["subtasks"][0]["params"]["waypoint"] == "kitchen"
    assert graph["subtasks"][3]["params"]["waypoint"] == "desk"


def test_waypoints_match_the_apartment_file():
    poses = load_waypoints_file(_WAYPOINTS)
    assert set(poses) == {"kitchen", "desk", "door"}
    assert poses["kitchen"].x == pytest.approx(-1.9)
    assert poses["kitchen"].y == pytest.approx(0.7)
    assert poses["desk"].x == pytest.approx(2.55)
    assert poses["desk"].y == pytest.approx(-0.45)


def test_unknown_waypoint_is_rejected():
    poses = load_waypoints_file(_WAYPOINTS)
    with pytest.raises(NavGoalError) as caught:
        resolve_nav_goal({"waypoint": "bench"}, poses)
    assert caught.value.reason == "rejected"
    assert "rejected" in str(caught.value)


def test_classify_nav_reasons():
    assert classify_nav(accepted=False, timed_out=False, status=None) == "rejected"
    assert classify_nav(accepted=True, timed_out=True, status=4) == "timeout"
    assert classify_nav(accepted=True, timed_out=False, status=6) == "aborted"
    assert classify_nav(accepted=True, timed_out=False, status=5) == "aborted"
    assert classify_nav(accepted=True, timed_out=False, status=4) == "succeeded"
    assert classify_nav(accepted=None, timed_out=False, status=None) == "timeout"


def test_nav_abort_retries_once_before_motion():
    assert should_retry_nav_abort(status=6, moved_m=0.01, retries_used=0) is True
    assert should_retry_nav_abort(status=6, moved_m=0.01, retries_used=1) is False
    assert should_retry_nav_abort(status=6, moved_m=0.2, retries_used=0) is False
    assert should_retry_nav_abort(status=4, moved_m=0.0, retries_used=0) is False


def test_vla_scores_only_cube_in_bin():
    success = vla_outcome(
        in_bin=True,
        pose_error="",
        task="pick up the cube and place it in the bin",
        cube=(0.4, 1.1, 0.75),
        bin_pose=(0.4, 1.1, 0.73),
    )
    assert success.ok is True
    assert success.reason == "cube in bin"
    missed = vla_outcome(
        in_bin=False,
        pose_error="",
        task="pick up the cube and place it in the bin",
        cube=(0.1, 1.0, 0.75),
        bin_pose=(0.4, 1.1, 0.73),
    )
    assert missed.ok is False
    assert missed.reason == "timeout"
    unread = vla_outcome(
        in_bin=False,
        pose_error="gz failed",
        task="pick up the cube and place it in the bin",
        cube=None,
        bin_pose=None,
    )
    assert unread.ok is False
    assert unread.reason == "pose_unread"


def test_subtasks_run_in_dependency_order():
    seen = []

    def execute(task, on_progress):
        seen.append(task["id"])
        on_progress(0.5)
        if task["backend"] == "vla":
            return vla_outcome(
                in_bin=True,
                pose_error="",
                task="pick",
                cube=(0.4, 1.1, 0.75),
                bin_pose=(0.4, 1.1, 0.73),
            )
        return _ok()

    graph = load_graph(example_graph_path())
    record = execute_graph(graph, {"nav2": execute, "vla": execute})
    assert seen == ["go-kitchen", "approach-pick", "pick-cube", "return-bench"]
    queued = record.events[:4]
    assert [event["status"] for event in queued] == ["queued"] * 4
    assert [event["subtaskId"] for event in queued] == seen
    assert [row["status"] for row in record.subtasks] == ["done"] * 4
    assert record.replans == []
    assert record.vla_summary["success"] is True


def test_failure_skips_dependents_and_requests_replan():
    calls = []

    def nav_only(task, _on_progress):
        calls.append(task["id"])
        return _ok()

    graph = _chain(["nav2", "rl_nav", "nav2"])
    record = execute_graph(graph, {"nav2": nav_only})
    assert calls == ["step0"]
    assert [row["status"] for row in record.subtasks] == ["done", "failed", "skipped"]
    assert record.subtasks[1]["message"] == "backend unavailable"
    assert record.subtasks[2]["reason"] == 'Dependency "step1" did not complete'
    assert record.subtasks[2]["duration_s"] is None
    assert record.replans == [
        {
            "type": "replan_request",
            "failedSubtaskId": "step1",
            "reason": "backend unavailable",
        }
    ]
    assert record.vla_summary is None


def test_executor_exception_fails_that_subtask_only():
    def execute(task, _on_progress):
        if task["id"] == "step1":
            raise RuntimeError("boom")
        return _ok()

    record = execute_graph(_chain(["nav2", "vla", "nav2"]), {"nav2": execute, "vla": execute})
    assert record.subtasks[1]["status"] == "failed"
    assert "boom" in record.subtasks[1]["message"]
    assert record.subtasks[2]["status"] == "skipped"
    assert len(record.replans) == 1


def test_every_exit_hands_control_back():
    calls, publish, observe = _handback()
    graph = _chain(["nav2"])
    record = run_and_restore(graph, {"nav2": lambda _task, _progress: _ok()}, publish, observe)
    assert calls == ["stop"]
    assert record.handback_confirmed is True
    assert record.final_control_mode == "teleop"
    assert record.final_policy_enabled is False

    calls.clear()

    def fail(_task, _progress):
        return Outcome(False, "timeout", "timeout: not reached", {})

    failed = run_and_restore(graph, {"nav2": fail}, publish, observe)
    assert calls == ["stop"]
    assert failed.handback_confirmed is True
    assert failed.subtasks[0]["status"] == "failed"

    calls.clear()
    holder = {}
    with pytest.raises(MissionGraphError):
        run_and_restore({"schema": "nope"}, {}, publish, observe, holder=holder)
    assert calls == ["stop"]
    assert holder["record"].handback_confirmed is True

    calls.clear()

    def interrupt(_task, _progress):
        raise KeyboardInterrupt

    with pytest.raises(KeyboardInterrupt):
        run_and_restore(graph, {"nav2": interrupt}, publish, observe, holder=holder)
    assert calls == ["stop"]
    assert holder["record"].handback_confirmed is True
    assert holder["record"].subtasks[0]["status"] == "failed"
    assert holder["record"].subtasks[0]["reason"] == "interrupted"


def test_handback_retries_until_teleop_is_confirmed():
    state = {"n": 0}

    def publish() -> None:
        state["n"] += 1

    def observe():
        if state["n"] >= 3:
            return "teleop", False
        return "vla", True

    mode, enabled, used = return_control_to_teleop(publish, observe, attempts=5)
    assert (mode, enabled, used) == ("teleop", False, 3)
    mode, enabled, used = return_control_to_teleop(
        lambda: None, lambda: ("nav2", True), attempts=4
    )
    assert used == 4
    assert mode == "nav2"
    assert enabled is True


def test_log_schema_accepts_a_measured_failure_and_rejects_inventions(tmp_path):
    def execute(task, on_progress):
        on_progress(0.25)
        if task["backend"] == "vla":
            return vla_outcome(
                in_bin=False,
                pose_error="",
                task=task["params"].get("task", "pick"),
                cube=(0.1, 1.0, 0.75),
                bin_pose=(0.4, 1.1, 0.73),
                guard_trips={"black_frame": 1, "stale_inference": 2},
                latency_ms={"mean": 10.0, "p50": 9.0, "p95": 12.0},
                policy_commands_seen=4,
                policy_commands_forwarded=4,
            )
        if task["id"] == "return-bench":
            return Outcome(False, "timeout", "timeout: not reached within 25 s", {
                "goal_x": 2.55,
                "goal_y": -0.45,
                "goal_yaw": 1.5708,
            })
        return Outcome(True, "succeeded", "succeeded", {"goal_x": 0.0, "goal_y": 0.0, "goal_yaw": 0.0, "nav2_status": 4})

    calls, publish, observe = _handback()
    record = run_and_restore(
        load_graph(example_graph_path()),
        {"nav2": execute, "vla": execute},
        publish,
        observe,
    )
    document = _document(record, notes="Measured in Gazebo. C:/Users/alice/ohho/log")
    assert validate_mission_log(document) == []
    json_path, md_path = write_mission_logs(tmp_path, document)
    text = json_path.read_text(encoding="utf-8")
    assert "alice" not in text
    assert "C:/Users/user/" in text
    assert "sim_only" in text
    loaded = json.loads(text)
    assert loaded["sim_only"] is True
    assert loaded["vla_summary"]["success"] is False
    assert loaded["vla_summary"]["scorer"] == "cube_in_bin"
    assert loaded["final_control_mode"] == "teleop"
    assert loaded["final_policy_enabled"] is False
    assert md_path.is_file()
    assert calls

    forged = dict(document)
    forged["sim_only"] = False
    assert validate_mission_log(forged)
    forged = json.loads(text)
    forged["subtasks"][3]["duration_s"] = 1.0
    # return-bench is failed in this scenario, so give a skipped row a duration.
    forged["subtasks"][2]["status"] = "skipped"
    forged["subtasks"][2]["duration_s"] = 3.0
    assert any("duration" in error for error in validate_mission_log(forged))


def _nav_budget_token(seconds: float) -> str:
    if seconds == int(seconds):
        return str(int(seconds))
    return str(seconds)


def _launch_nav_default_uses_constant(source: str) -> bool:
    tree = ast.parse(source)
    imported = False
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.ImportFrom)
            and node.module == "omnibot_lerobot.sim_mission_runner"
            and any(alias.name == "NAV_TIMEOUT_S" for alias in node.names)
        ):
            imported = True
    if not imported:
        return False
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if not isinstance(func, ast.Name) or func.id != "DeclareLaunchArgument":
            continue
        if not node.args or not isinstance(node.args[0], ast.Constant):
            continue
        if node.args[0].value != "nav_timeout_s":
            continue
        value = next(
            (kw.value for kw in node.keywords if kw.arg == "default_value"),
            None,
        )
        if (
            isinstance(value, ast.Call)
            and isinstance(value.func, ast.Name)
            and value.func.id == "str"
            and len(value.args) == 1
            and isinstance(value.args[0], ast.Name)
            and value.args[0].id == "NAV_TIMEOUT_S"
        ):
            return True
    return False


def _ros2_launch_blocks(section: str) -> list[str]:
    return [
        body
        for body in re.findall(r"```bash\n(.*?)```", section, re.S)
        if "sim_mixed_task.launch.py" in body
    ]


def test_default_nav_budget_covers_recorded_approach_legs():
    """Bare-launch nav budget matches the runner, the launch file, and the docs."""
    assert NAV_TIMEOUT_S >= 150.0
    launch = (_PKG_DIR / "launch" / "sim_mixed_task.launch.py").read_text(encoding="utf-8")
    assert _launch_nav_default_uses_constant(launch)
    dispatch = (_PKG_DIR / "omnibot_lerobot" / "sim_mission_dispatch.py").read_text(
        encoding="utf-8"
    )
    assert 'declare_parameter("nav_timeout_s", NAV_TIMEOUT_S)' in dispatch
    graph = load_graph(example_graph_path())
    for task in graph["subtasks"]:
        if task["backend"] == "nav2":
            assert "timeout_s" not in (task.get("params") or {})
    docs = (_REPO / "docs" / "sim-mixed-task.md").read_text(encoding="utf-8")
    sentence = (
        f"The default nav budget is {_nav_budget_token(NAV_TIMEOUT_S)} simulation seconds."
    )
    assert sentence in docs
    cpu, gpu = docs.split("## GPU", 1)
    cpu_launches = _ros2_launch_blocks(cpu)
    assert cpu_launches
    assert any("nav_timeout_s:=25" in block for block in cpu_launches)
    gpu_launches = _ros2_launch_blocks(gpu)
    assert gpu_launches
    assert all("nav_timeout_s:=" not in block for block in gpu_launches)
    sim = (_PKG_DIR / "test" / "test_sim_mission_sim.py").read_text(encoding="utf-8")
    assert "nav_timeout_s:=25" in sim
    workflow = (_REPO / ".github" / "workflows" / "sim-mission.yml").read_text(encoding="utf-8")
    assert "test_sim_mission_sim.py" in workflow


def test_launch_is_sim_only_and_keeps_the_safety_path():
    launch = (_PKG_DIR / "launch" / "sim_mixed_task.launch.py").read_text(encoding="utf-8")
    source = (_PKG_DIR / "omnibot_lerobot" / "sim_mission_dispatch.py").read_text(encoding="utf-8")
    assert "isolation_failure" in launch
    assert "OHHO_ARM_HARDWARE" in launch
    assert "use_sim_time" in launch
    assert 'default_value="false"' in launch or "gui" in launch
    assert "sim.launch.py" in launch
    assert "teleop_safety.launch.py" in launch
    assert "autonomous_navigation.launch.py" in launch
    assert 'cmd_vel_from_mux": "true"' in launch or "cmd_vel_from_mux" in launch
    assert "pick_place" in launch
    assert "robot.launch.py" not in launch
    assert "sim_mission_dispatch" in launch
    assert '"sim_session": True' in launch
    start = source.split("def _enable_policy", 1)[1].split("def _publish_stop", 1)[0]
    assert start.index("_task_pub.publish") < start.index("_enable_pub.publish")
    assert start.index("_enable_pub.publish") < start.index("_arm_mode_pub.publish")
    assert start.index("_arm_mode_pub.publish") < start.index("_control_pub.publish")
    stop = source.split("def _publish_stop", 1)[1].split("def _publish_mode", 1)[0]
    assert stop.index("_control_pub.publish") < stop.index("_enable_pub.publish")
    assert stop.index("_enable_pub.publish") < stop.index("_publish_zero_vla")
    assert stop.index("_publish_zero_vla") < stop.index("_arm_mode_pub.publish")
    assert "OHHO_ARM_HARDWARE" in source
    assert "isolation_failure" in source
