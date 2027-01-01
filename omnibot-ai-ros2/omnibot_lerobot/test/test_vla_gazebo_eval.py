# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Eval-log schema, latency stats, and the cube-in-bin scorer. No ROS."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
import threading

import pytest

_PKG_DIR = Path(__file__).resolve().parents[1]
_REPO = _PKG_DIR.parents[1]
if str(_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_PKG_DIR))

from omnibot_lerobot.vla_gazebo_eval import (  # noqa: E402
    VlaGazeboEval,
    cube_in_bin,
    git_sha,
    latency_stats,
    make_eval_document,
    make_trial_row,
    percentile_policy,
    pick_place_api,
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


class _Msg:
    def __init__(self) -> None:
        self.data = None


class _Vec:
    def __init__(self) -> None:
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class _Twist:
    def __init__(self) -> None:
        self.linear = _Vec()
        self.angular = _Vec()


class _Log:
    def error(self, *_args, **_kwargs) -> None:
        return None

    def info(self, *_args, **_kwargs) -> None:
        return None


class _Pub:
    def __init__(self, node, topic: str, log: list) -> None:
        self._node = node
        self._topic = topic
        self._log = log

    def publish(self, msg) -> None:
        if self._topic == "/cmd_vel/vla":
            data = (msg.linear.x, msg.linear.y, msg.angular.z)
        else:
            data = msg.data
        self._log.append((self._topic, data))
        if self._topic == "/control_mode":
            self._node._control_mode = str(data).strip().lower()
        elif self._topic == "/policy/enable":
            self._node._enable_state = bool(data)
        elif self._topic == "/arm/cmd_mode":
            self._node._arm_mode = str(data).strip().lower()


def _stop_indexes(published: list) -> tuple[int, int, int, int]:
    """Indexes of the stop burst after the last policy enable."""
    last_on = max(
        index
        for index, (topic, data) in enumerate(published)
        if topic == "/policy/enable" and data is True
    )
    tail = published[last_on + 1 :]

    def find(topic: str, data, start: int) -> int:
        for index in range(start, len(tail)):
            if tail[index] == (topic, data):
                return index
        raise AssertionError(tail)

    teleop = find("/control_mode", "teleop", 0)
    disabled = find("/policy/enable", False, teleop)
    zero = find("/cmd_vel/vla", (0.0, 0.0, 0.0), disabled)
    arm = find("/arm/cmd_mode", "policy", zero)
    return teleop, disabled, zero, arm


def _eval_node(tmp_path, monkeypatch):
    monkeypatch.delenv("OHHO_ARM_HARDWARE", raising=False)
    monkeypatch.setattr(
        "omnibot_lerobot.vla_gazebo_eval.isolation_failure",
        lambda: None,
    )
    node = VlaGazeboEval.__new__(VlaGazeboEval)
    node._output_dir = tmp_path
    node._task = "pick up the cube and place it in the bin"
    node._model_type = "smolvla"
    node._checkpoint = "lerobot/smolvla_base"
    node._device = "cpu"
    node._trials = 1
    node._seed_start = 446
    node._trial_timeout_s = 45.0
    node._ready_timeout_s = 1.0
    node._world = "apartment"
    node._plumbing = False
    node._layout = "standard"
    node._spawn = (0.20, 1.6575, 0.05, -1.5707963267948966)
    node._sim_session = True
    node._lock = threading.Lock()
    node._runtime = None
    node._control_mode = ""
    node._arm_mode = "policy"
    node._enable_state = None
    node._policy_engaged = False
    node._arm_mode_restore = "policy"
    node._stop_interrupted = False
    node._abort_logged = False
    node._guard_counts = {"black_frame": 0, "stale_inference": 0}
    node._inference_errors = 0
    node._samples_ms = []
    node._diagnostics = {}
    node._policy_commands_seen = 0
    node._policy_commands_forwarded = 0
    node._last_policy_positions = None
    node._max_joint_delta = None
    node._guard_violated = False
    node._images = {}
    published = []
    node._string = _Msg
    node._bool = _Msg
    node._twist = _Twist
    node._control_pub = _Pub(node, "/control_mode", published)
    node._enable_pub = _Pub(node, "/policy/enable", published)
    node._arm_mode_pub = _Pub(node, "/arm/cmd_mode", published)
    node._task_pub = _Pub(node, "/policy/task", published)
    node._base_pub = _Pub(node, "/cmd_vel/vla", published)
    node.get_logger = lambda: _Log()
    node._publish_for = lambda _seconds, callback: callback()
    node._wait_until = lambda _timeout, ready: bool(ready())
    node._spin_sleep = lambda _seconds: None
    runtime = {
        "loaded": True,
        "dummy": False,
        "max_joint_delta_rad": 0.15,
        "model_type": "smolvla",
        "checkpoint": "lerobot/smolvla_base",
        "device": "cpu",
        "gpu_name": None,
        "torch_version": None,
        "lerobot_version": None,
        "image_keys": [],
    }

    def wait_runtime():
        node._runtime = runtime
        return runtime

    node._wait_runtime = wait_runtime
    node._wait_scene = lambda _runtime: None
    node._move_scene = lambda _seed: ""
    node._read_poses = lambda: ((0.0, 0.0, 0.0), (0.40, 1.10, 0.73), "")
    node._published = published
    return node


def _log(tmp_path):
    return json.loads((tmp_path / "vla_gazebo_eval.json").read_text(encoding="utf-8"))


def test_sim_session_defaults_off_and_launch_opts_in():
    source = (_PKG_DIR / "omnibot_lerobot" / "vla_gazebo_eval.py").read_text(encoding="utf-8")
    launch = (_PKG_DIR / "launch" / "vla_gazebo_eval.launch.py").read_text(encoding="utf-8")
    assert 'declare_parameter("sim_session", False)' in source
    assert '"sim_session": True' in launch
    assert "robot.launch.py" not in launch
    assert "sim.launch.py" in launch


def test_trial_exception_returns_to_teleop(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)

    def boom(_cube, _bin_pose):
        raise RuntimeError("cube_in_bin failed")

    monkeypatch.setattr("omnibot_lerobot.vla_gazebo_eval.cube_in_bin", boom)
    assert node.run_eval() == 2
    _stop_indexes(node._published)
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["run_status"] == "not_run"
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert "RuntimeError" in document["notes"]
    assert "cube_in_bin failed" in document["notes"]


def test_keyboard_interrupt_returns_to_teleop_and_reraises(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)

    def boom(_cube, _bin_pose):
        raise KeyboardInterrupt

    monkeypatch.setattr("omnibot_lerobot.vla_gazebo_eval.cube_in_bin", boom)
    with pytest.raises(KeyboardInterrupt):
        node.run_eval()
    _stop_indexes(node._published)
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["run_status"] == "not_run"
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert "KeyboardInterrupt" in document["notes"]


def test_timeout_returns_to_teleop(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._trial_timeout_s = 0.0
    assert node.run_eval() == 0
    _stop_indexes(node._published)
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["run_status"] == "ran"
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert document["trials_detail"][0]["outcome"] == "timeout"


def test_return_to_teleop_failure_is_logged(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)

    def trial(_index, _seed):
        node._enable_policy()
        node._control_mode = "vla"
        node._enable_state = True
        raise RuntimeError("make_trial_row failed")

    def boom():
        raise RuntimeError("mux down")

    node._run_trial = trial
    node._return_to_teleop = boom
    assert node.run_eval() == 2
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["run_status"] == "not_run"
    assert "make_trial_row failed" in document["notes"]
    assert "return to teleop failed" in document["notes"]
    assert "mux down" in document["notes"]
    assert document["final_control_mode"] == "vla"
    assert document["final_policy_enabled"] is True


def test_failed_stop_stays_engaged_and_abort_retries(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    calls = {"n": 0}

    def flaky():
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("mux down")
        return VlaGazeboEval._return_to_teleop(node)

    node._return_to_teleop = flaky
    node._enable_policy()
    node._control_mode = "vla"
    node._enable_state = True
    note = node._stop_policy()
    assert calls["n"] == 1
    assert node._policy_engaged is True
    assert "mux down" in note
    assert "return to teleop failed" in note

    node._abort_after_stop("later abort")
    assert calls["n"] >= 2
    assert node._policy_engaged is False
    _stop_indexes(node._published)
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert "later abort" in document["notes"]


def test_unconfirmed_stop_stays_engaged(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)

    def silent():
        return node._control_mode, node._enable_state

    node._enable_policy()
    node._control_mode = "vla"
    node._enable_state = True
    node._return_to_teleop = silent
    note = node._stop_policy(force=True)
    assert node._policy_engaged is True
    assert "control='vla'" in note
    assert "policy_enabled=True" in note


def test_permanent_stop_failure_is_not_a_clean_run(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)

    def trial(_index, _seed):
        node._enable_policy()
        node._control_mode = "vla"
        node._enable_state = True
        return _row()

    def boom():
        raise RuntimeError("mux down")

    node._run_trial = trial
    node._return_to_teleop = boom
    code = node.run_eval()
    assert code != 0
    assert node._policy_engaged is True
    document = _log(tmp_path)
    assert validate_eval_log(document) == []
    assert document["run_status"] != "ran"
    assert document["claims_task_success"] is False
    assert "return to teleop failed" in document["notes"]
    assert "mux down" in document["notes"]
    assert document["final_control_mode"] == "vla"
    assert document["final_policy_enabled"] is True
    assert "control='vla'" in document["notes"]
    assert "policy_enabled=True" in document["notes"]


def test_not_run_log_keeps_reported_final_state():
    document = make_eval_document(
        task="pick up the cube and place it in the bin",
        model_type="smolvla",
        checkpoint="lerobot/smolvla_base",
        device="cpu",
        gpu_name=None,
        torch_version=None,
        lerobot_version=None,
        world="apartment",
        seeds=[446],
        run_status="not_run",
        notes="",
        not_run_reason="RuntimeError: cube_in_bin failed",
        final_control_mode="teleop",
        final_policy_enabled=False,
        git_sha_value="abc",
        timestamp_utc="2026-11-30T00:00:00Z",
    )
    assert validate_eval_log(document) == []
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert document["successes"] is None


def test_cube_passing_through_the_bin_is_not_a_success(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._sim_time = 0.0

    def spin(seconds):
        node._sim_time += seconds

    node._spin_sleep = spin
    inside = iter([True, False])
    monkeypatch.setattr(
        "omnibot_lerobot.vla_gazebo_eval.cube_in_bin",
        lambda _cube, _bin: next(inside, False),
    )
    assert node.run_eval() == 0
    row = _log(tmp_path)["trials_detail"][0]
    assert row["outcome"] == "timeout"
    # Gazebo seconds, although no wall time passed.
    assert 45.0 <= row["duration_s"] < 47.0


def test_a_crashed_position_reader_is_tried_again():
    text = (
        'pose { name: "pick_cube" position { x: 1 y: 2 z: 3 } }\n'
        'pose { name: "place_bin" position { x: 4 y: 5 z: 6 } }\n'
    )
    api = pick_place_api()
    text = text.replace("pick_cube", api.CUBE_NAME).replace("place_bin", api.BIN_NAME)
    node = VlaGazeboEval.__new__(VlaGazeboEval)
    node._world = "apartment"
    crashes = [RuntimeError("exit -11"), RuntimeError("exit -11")]

    def read(_argv, timeout):
        if crashes:
            raise crashes.pop()
        return text

    node._run_command = read
    assert node._read_poses() == ((1.0, 2.0, 3.0), (4.0, 5.0, 6.0), "")
    crashes.extend(RuntimeError("exit -11") for _ in range(3))
    assert node._read_poses() == (None, None, "pose read failed: exit -11")


def test_low_layout_homes_the_arm_and_reports_a_failure(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._layout = "low"
    node._trial_timeout_s = 0.0
    node._home_arm = lambda: "arm home: not reached in 20 s"
    assert node.run_eval() == 0
    assert "arm home" in _log(tmp_path)["trials_detail"][0]["detail"]


def test_progress_is_written_while_the_trials_run(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._trial_timeout_s = 0.0
    assert node.run_eval() == 0
    lines = (tmp_path / "progress.jsonl").read_text(encoding="utf-8").splitlines()
    events = [json.loads(line) for line in lines]
    assert [e["event"] for e in events] == ["trial_started", "trial_finished"]
    assert events[1]["video"] is None
    detail = _log(tmp_path)["trials_detail"][0]
    assert {key: events[1][key] for key in detail} == detail


def test_a_video_fault_does_not_change_the_score(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._record_video = True

    class Broken:
        def __init__(self, *_args):
            pass

        def close(self):
            raise RuntimeError("disk full")

    monkeypatch.setattr("omnibot_lerobot.vla_gazebo_eval.TrialVideo", Broken)
    assert node.run_eval() == 0
    assert _log(tmp_path)["run_status"] == "ran"


def test_serve_key_comes_from_the_environment_only():
    launch = (_PKG_DIR / "launch" / "vla_gazebo_eval.launch.py").read_text(encoding="utf-8")
    assert '"serve_api_key": os.environ.get("OHHO_SERVE_API_KEY", "")' in launch
    assert 'DeclareLaunchArgument("serve_api_key"' not in launch


def test_rl_arm_runs_through_its_own_mux_mode(tmp_path, monkeypatch):
    node = _eval_node(tmp_path, monkeypatch)
    node._model_type = node._arm_source = "rl_arm"
    waited = node._wait_runtime

    def runtime():
        found = waited()
        found.update(model_type="rl_arm", max_joint_delta_rad=0.05)
        return found

    node._wait_runtime = runtime
    assert node.run_eval() == 0
    log = _log(tmp_path)
    assert log["run_status"] == "ran" and log["guard_active"] is True
    assert log["camera_frames_seen"] is False
    assert "exact cube and bin poses by the simulator" in log["notes"]
    modes = [value for topic, value in node._published if topic == "/arm/cmd_mode"]
    assert "rl_arm" in modes


def test_a_camera_policy_without_a_camera_list_still_needs_every_camera():
    node = VlaGazeboEval.__new__(VlaGazeboEval)
    assert len(node._required_keys({"image_keys": []})) > 0
    node._arm_source = "rl_arm"
    assert node._required_keys({"image_keys": []}) == []


def test_simulated_poses_are_turned_into_the_robot_frame():
    import math

    pytest.importorskip("rclpy")
    from omnibot_lerobot.sim_pick_poses import in_robot_frame

    # The robot of the low scene looks along -y.
    x, y, z, yaw = in_robot_frame(
        (0.20, 1.6575, 0.001, -math.pi / 2), (0.05, 1.30, 0.19, 0.0)
    )
    assert (x, y, z) == pytest.approx((0.3575, -0.15, 0.116))
    assert yaw == pytest.approx(math.pi / 2)


def test_a_scene_without_a_moving_arm_is_not_scored():
    node = VlaGazeboEval.__new__(VlaGazeboEval)
    node._arm_source, node._clock_seen, node._measured = "rl_arm", True, None
    node._lock, node._images = threading.Lock(), {}
    node._ready_timeout_s = 0.0
    node._read_poses = lambda: ((0, 0, 0), (0, 0, 0), "")
    node._wait_until = lambda _timeout, ready: bool(ready())
    assert "arm joint positions" in node._wait_scene({"image_keys": []})
    node._measured = [0.0] * 6
    assert node._wait_scene({"image_keys": []}) is None
