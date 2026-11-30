# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Sim-only mixed mission: Nav2, VLA pick, return.

The process refuses to run unless ``ROS_LOCALHOST_ONLY=1`` and
``ROS_DOMAIN_ID`` is a canonical integer from 0 to 232 other than 30, and
unless this is a Gazebo session (``sim_session``). It does not set
``OHHO_ARM_HARDWARE`` and it does not change PolicyGuard, the muxes, or
e-stop. On every exit it publishes the headset Stop sequence and retries
until ``/control_mode`` is teleop and ``/policy/enable`` is false.
"""

from __future__ import annotations

from dataclasses import replace
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
from typing import Any, Callable

from omnibot_lerobot.sim_mission_log import make_mission_document, write_mission_logs
from omnibot_lerobot.sim_mission_nav import NavController
from omnibot_lerobot.sim_mission_runner import (
    HANDBACK_ATTEMPTS,
    NAV_TIMEOUT_S,
    READY_TIMEOUT_S,
    VLA_TIMEOUT_S,
    MissionRecord,
    NavGoalError,
    Outcome,
    example_graph_path,
    load_graph,
    load_waypoints_file,
    refusal_record,
    resolve_nav_goal,
    return_control_to_teleop,
    run_and_restore,
    vla_outcome,
)
from omnibot_lerobot.vla_gazebo_eval import (
    IMAGE_TOPICS,
    MAX_JOINT_DELTA_RAD,
    cube_in_bin,
    git_sha,
    isolation_failure,
    latency_stats,
    pick_place_api,
    utc_now,
)

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Bool, Float64, String
    from geometry_msgs.msg import Twist
except ImportError:
    rclpy = None
    Node = object
    Image = JointState = Bool = Float64 = String = Twist = None
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None

EVENT_TOPIC = "/ohho/mission/events"
REPLAN_TOPIC = "/ohho/mission/replan"
DEFAULT_TASK = "pick up the cube and place it in the bin"


def _output_dir_from_argv(argv: list[str] | None) -> Path:
    text = " ".join(argv if argv is not None else sys.argv)
    match = re.search(r"output_dir:=(\S+)", text)
    if match:
        return Path(match.group(1))
    return Path("/tmp/omnibot-sim-mission")


def _round_latency(samples: list[float]) -> dict[str, float] | None:
    stats = latency_stats(samples)
    if not stats:
        return None
    return {key: round(float(stats[key]), 3) for key in ("mean", "p50", "p95")}


class SimMissionDispatch(Node):
    """Run one task graph inside an already-started Gazebo session."""

    def __init__(self) -> None:
        super().__init__("sim_mission_dispatch")
        self.declare_parameter("sim_session", False)
        self.declare_parameter("output_dir", "/tmp/omnibot-sim-mission")
        self.declare_parameter("graph_path", str(example_graph_path()))
        self.declare_parameter("waypoint_file", "")
        self.declare_parameter("world", "apartment")
        self.declare_parameter("model_type", "smolvla")
        self.declare_parameter("checkpoint", "lerobot/smolvla_base")
        self.declare_parameter("device", "cuda")
        self.declare_parameter("nav_timeout_s", NAV_TIMEOUT_S)
        self.declare_parameter("vla_timeout_s", VLA_TIMEOUT_S)
        self.declare_parameter("ready_timeout_s", READY_TIMEOUT_S)
        self.declare_parameter("handback_attempts", HANDBACK_ATTEMPTS)

        self._output_dir = Path(str(self.get_parameter("output_dir").value))
        self._graph_path = str(self.get_parameter("graph_path").value)
        self._waypoint_file = str(self.get_parameter("waypoint_file").value)
        self._world = str(self.get_parameter("world").value)
        self._model_type = str(self.get_parameter("model_type").value)
        self._checkpoint = str(self.get_parameter("checkpoint").value)
        self._device = str(self.get_parameter("device").value)
        self._nav_timeout_s = float(self.get_parameter("nav_timeout_s").value)
        self._vla_timeout_s = float(self.get_parameter("vla_timeout_s").value)
        self._ready_timeout_s = float(self.get_parameter("ready_timeout_s").value)
        self._handback_attempts = int(self.get_parameter("handback_attempts").value)
        self._sim_session = bool(self.get_parameter("sim_session").value)
        self._task_text = DEFAULT_TASK
        self._arm_mode_restore = "policy"
        self._policy_engaged = False

        self._lock = threading.Lock()
        self._runtime: dict[str, Any] | None = None
        self._clock_seen = False
        self._images: dict[str, bool] = {}
        self._guard = {"black_frame": 0, "stale_inference": 0}
        self._samples_ms: list[float] = []
        self._policy_commands = 0
        self._forwarded = 0
        self._control_mode = ""
        self._arm_mode = ""
        self._enable_state: bool | None = None
        self._window = {"black": 0, "stale": 0, "samples": 0, "commands": 0, "forwarded": 0}
        self._waypoints: dict[str, Any] = {}
        self._waypoint_error = ""

        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        events = QoSProfile(
            depth=100,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self._task_pub = self.create_publisher(String, "/policy/task", 10)
        self._enable_pub = self.create_publisher(Bool, "/policy/enable", 10)
        self._arm_mode_pub = self.create_publisher(String, "/arm/cmd_mode", 10)
        self._control_pub = self.create_publisher(String, "/control_mode", 10)
        self._base_pub = self.create_publisher(Twist, "/cmd_vel/vla", 10)
        self._events_pub = self.create_publisher(String, EVENT_TOPIC, events)
        self._replan_pub = self.create_publisher(String, REPLAN_TOPIC, events)
        self.create_subscription(String, "/policy/runtime", self._on_runtime, latched)
        self.create_subscription(String, "/policy/guard_event", self._on_guard, 10)
        self.create_subscription(Float64, "/policy/inference_ms", self._on_inference_ms, 10)
        self.create_subscription(JointState, "/arm/joint_commands/policy", self._on_policy_arm, 10)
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
        self._nav = NavController(self)
        self._load_waypoints()

    def _load_waypoints(self) -> None:
        path = self._waypoint_file.strip()
        if not path:
            try:
                from ament_index_python.packages import get_package_share_directory

                installed = Path(get_package_share_directory("omnibot_navigation")) / "config" / "waypoints.yaml"
                if installed.is_file():
                    path = str(installed)
            except Exception:
                path = ""
        if not path:
            from omnibot_lerobot.vla_gazebo_eval import repo_root

            root = repo_root()
            if root is not None:
                candidate = root / "omnibot-ros2" / "omnibot_navigation" / "config" / "waypoints.yaml"
                if candidate.is_file():
                    path = str(candidate)
        try:
            self._waypoints = load_waypoints_file(path) if path else {}
            if not self._waypoints:
                self._waypoint_error = "waypoints.yaml was not found"
        except Exception as exc:
            self._waypoints = {}
            self._waypoint_error = str(exc)

    def run(self) -> int:
        """Execute the graph. Returns 0 when every subtask succeeds."""
        holder: dict[str, Any] = {}
        try:
            graph = load_graph(self._graph_path)
        except Exception as exc:
            self._finish_refusal(refusal_record({}, f"{type(exc).__name__}: {exc}"))
            return 2
        reason = self._refusal_reason()
        if reason:
            self._finish_refusal(refusal_record(graph, reason))
            return 3
        if self._arm_mode in ("policy", "rl_arm"):
            self._arm_mode_restore = self._arm_mode
        try:
            record = run_and_restore(
                graph,
                {"nav2": self._run_nav, "vla": self._run_vla},
                self._publish_stop,
                self._observe,
                attempts=self._handback_attempts,
                on_event=self._on_event,
                on_replan=self._on_replan,
                holder=holder,
            )
        except KeyboardInterrupt:
            self._persist(holder.get("record"))
            raise
        except Exception as exc:
            self.get_logger().error(f"mission failed: {exc}")
            self._persist(holder.get("record"))
            return 2
        self._persist(record)
        if any(row["status"] == "failed" for row in record.subtasks):
            return 1
        return 0

    def _refusal_reason(self) -> str:
        if os.environ.get("OHHO_ARM_HARDWARE"):
            return "OHHO_ARM_HARDWARE is set. This mission is simulation only."
        failure = isolation_failure()
        if failure:
            return failure
        if not self._sim_session:
            return "sim_session is false. Refusing to run outside Gazebo."
        return ""

    def _finish_refusal(self, record: MissionRecord) -> None:
        try:
            mode, enabled, used = return_control_to_teleop(
                self._publish_stop, self._observe, attempts=self._handback_attempts
            )
            record = replace(
                record,
                final_control_mode=mode or "",
                final_policy_enabled=enabled,
                handback_attempts=used,
                handback_confirmed=mode == "teleop" and enabled is False,
            )
        except Exception as exc:
            record = replace(record, notes=f"{record.notes}; return to teleop failed: {exc}")
        self._persist(record)

    def _persist(self, record: MissionRecord | None) -> None:
        if record is None:
            return
        runtime = self._runtime if isinstance(self._runtime, dict) else {}
        try:
            document = make_mission_document(
                record,
                git_sha_value=git_sha(),
                timestamp_utc=utc_now(),
                world=self._world,
                model_type=str(runtime.get("model_type") or self._model_type),
                checkpoint=str(runtime.get("checkpoint") or self._checkpoint),
                device=str(runtime.get("device") or self._device or "not run"),
                gpu_name=runtime.get("gpu_name"),
                torch_version=runtime.get("torch_version"),
                lerobot_version=runtime.get("lerobot_version"),
                budgets_s={
                    "nav": self._nav_timeout_s,
                    "vla": self._vla_timeout_s,
                    "ready": self._ready_timeout_s,
                },
            )
            json_path, _md_path = write_mission_logs(self._output_dir, document)
        except Exception as exc:
            self.get_logger().error(f"could not write mission log: {exc}")
            return
        self.get_logger().info(f"MISSION log={json_path}")

    def _on_event(self, event: dict[str, Any]) -> None:
        self._publish_json(self._events_pub, event)
        if event.get("status") in ("done", "failed", "skipped"):
            self.get_logger().info(
                f"MISSION {event.get('subtaskId')} {event.get('status')} {event.get('message')}"
            )

    def _on_replan(self, event: dict[str, Any]) -> None:
        self._publish_json(self._replan_pub, event)
        self.get_logger().info(
            f"REPLAN {event.get('failedSubtaskId')} {event.get('reason')}"
        )

    def _publish_json(self, publisher: Any, payload: dict[str, Any]) -> None:
        message = String()
        message.data = json.dumps(payload, allow_nan=False)
        publisher.publish(message)

    def _run_nav(self, task: dict[str, Any], on_progress: Callable[[float], None]) -> Outcome:
        if self._waypoint_error and not self._waypoints:
            return Outcome(False, "rejected", f"rejected: {self._waypoint_error}", {})
        try:
            pose = resolve_nav_goal(task.get("params") or {}, self._waypoints)
        except NavGoalError as exc:
            return Outcome(False, exc.reason, str(exc), {})
        timeout = self._nav_timeout_s
        params = task.get("params") or {}
        if "timeout_s" in params:
            timeout = float(params["timeout_s"])
        self._prepare_nav()
        return self._nav.navigate(pose, timeout, self._ready_timeout_s, on_progress)

    def _run_vla(self, task: dict[str, Any], on_progress: Callable[[float], None]) -> Outcome:
        params = task.get("params") or {}
        self._task_text = str(params.get("task") or DEFAULT_TASK)
        timeout = float(params.get("timeout_s", self._vla_timeout_s))
        engaged = False
        try:
            blocked = self._wait_policy()
            if blocked is not None:
                return blocked
            blocked = self._wait_scene()
            if blocked is not None:
                return blocked
            self._mark_window()
            engaged = True
            self._policy_engaged = True
            self._enable_policy()
            return self._score_vla(timeout, on_progress)
        finally:
            if engaged:
                self._policy_engaged = False
                try:
                    return_control_to_teleop(
                        self._publish_stop, self._observe, attempts=self._handback_attempts
                    )
                except KeyboardInterrupt:
                    raise
                except Exception as exc:
                    self.get_logger().error(f"return to teleop failed: {exc}")

    def _wait_policy(self) -> Outcome | None:
        self._wait_until(self._ready_timeout_s, lambda: isinstance(self._runtime, dict))
        runtime = self._runtime if isinstance(self._runtime, dict) else None
        if runtime is None:
            return self._vla_failure("policy did not load", "policy did not load: no /policy/runtime")
        if runtime.get("dummy") or not runtime.get("loaded"):
            detail = runtime.get("error") or "policy adapter did not load"
            return self._vla_failure("policy did not load", f"policy did not load: {detail}")
        try:
            delta = float(runtime.get("max_joint_delta_rad", -1))
        except (TypeError, ValueError):
            delta = -1.0
        if abs(delta - MAX_JOINT_DELTA_RAD) > 1e-6:
            return self._vla_failure(
                "joint delta guard mismatch",
                f"joint delta guard mismatch: reported {delta}, expected {MAX_JOINT_DELTA_RAD}",
            )
        return None

    def _wait_scene(self) -> Outcome | None:
        def ready() -> bool:
            return self._clock_seen and self._frames_ready() and self._poses_present()

        if self._wait_until(self._ready_timeout_s, ready):
            return None
        missing = []
        if not self._clock_seen:
            missing.append("/clock")
        if not self._frames_ready():
            missing.append("camera frames")
        if not self._poses_present():
            missing.append("cube and bin poses")
        detail = "scene not ready: " + ", ".join(missing)
        return self._vla_failure("scene not ready", detail)

    def _score_vla(self, timeout: float, on_progress: Callable[[float], None]) -> Outcome:
        started = time.monotonic()
        deadline = started + max(0.0, timeout)
        cube = None
        bin_pose = None
        pose_error = ""
        in_bin = False
        while time.monotonic() < deadline:
            elapsed = time.monotonic() - started
            if timeout > 0.0:
                on_progress(min(0.99, elapsed / timeout))
            cube, bin_pose, pose_error = self._read_poses()
            if cube is not None and bin_pose is not None and cube_in_bin(cube, bin_pose):
                in_bin = True
                break
            self._spin(0.2)
        else:
            cube, bin_pose, pose_error = self._read_poses()
            in_bin = bool(
                cube is not None and bin_pose is not None and cube_in_bin(cube, bin_pose)
            )
        return vla_outcome(
            in_bin=in_bin,
            pose_error=pose_error,
            task=self._task_text,
            cube=cube,
            bin_pose=bin_pose,
            guard_trips=self._guard_delta(),
            latency_ms=_round_latency(self._sample_delta()),
            policy_commands_seen=self._count_delta("commands", self._policy_commands),
            policy_commands_forwarded=self._count_delta("forwarded", self._forwarded),
        )

    def _vla_failure(self, reason: str, message: str) -> Outcome:
        """A VLA subtask that stopped before cube_in_bin could succeed."""
        return Outcome(
            False,
            reason,
            message,
            {
                "task": self._task_text,
                "outcome": reason,
                "cube_xyz": None,
                "bin_xyz": None,
                "guard_trips": self._guard_delta(),
                "latency_ms": _round_latency(self._sample_delta()),
                "policy_commands_seen": 0,
                "policy_commands_forwarded": 0,
            },
        )

    def _prepare_nav(self) -> None:
        def hold() -> None:
            self._publish_mode("teleop")
            self._publish_enable(False)

        self._publish_for(0.2, hold)

        def armed() -> None:
            self._publish_enable(False)
            self._publish_arm("policy")
            self._publish_mode("nav2")

        self._publish_for(0.3, armed)

    def _enable_policy(self) -> None:
        """Headset Start order: task, enable, arm mode policy, control mode vla."""

        def publish() -> None:
            task = String()
            task.data = self._task_text
            enabled = Bool()
            enabled.data = True
            arm = String()
            arm.data = "policy"
            mode = String()
            mode.data = "vla"
            self._task_pub.publish(task)
            self._enable_pub.publish(enabled)
            self._arm_mode_pub.publish(arm)
            self._control_pub.publish(mode)

        self._publish_for(0.5, publish)
        self._wait_until(
            3.0,
            lambda: self._control_mode == "vla" and self._arm_mode == "policy",
        )

    def _publish_stop(self) -> None:
        """Headset Stop: teleop, disable, zero base, restore the arm mode."""

        def publish() -> None:
            mode = String()
            mode.data = "teleop"
            enabled = Bool()
            enabled.data = False
            self._control_pub.publish(mode)
            self._enable_pub.publish(enabled)
            self._publish_zero_vla()
            arm = String()
            arm.data = self._arm_mode_restore
            self._arm_mode_pub.publish(arm)

        self._publish_for(0.5, publish)
        self._nav.zero_cmd()

    def _publish_mode(self, value: str) -> None:
        message = String()
        message.data = value
        self._control_pub.publish(message)

    def _publish_arm(self, value: str) -> None:
        message = String()
        message.data = value
        self._arm_mode_pub.publish(message)

    def _publish_enable(self, value: bool) -> None:
        message = Bool()
        message.data = value
        self._enable_pub.publish(message)

    def _publish_zero_vla(self) -> None:
        message = Twist()
        message.linear.x = 0.0
        message.linear.y = 0.0
        message.angular.z = 0.0
        self._base_pub.publish(message)

    def _observe(self) -> tuple[str, bool | None]:
        return self._control_mode, self._enable_state

    def _spin(self, seconds: float) -> None:
        if rclpy is None or not rclpy.ok():
            return
        rclpy.spin_once(self, timeout_sec=seconds)

    def _publish_for(self, seconds: float, callback: Callable[[], None]) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            callback()
            self._spin(0.05)

    def _wait_until(self, timeout_s: float, ready: Callable[[], bool]) -> bool:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if ready():
                return True
            self._spin(0.1)
        return ready()

    def _frames_ready(self) -> bool:
        runtime = self._runtime if isinstance(self._runtime, dict) else {}
        keys = runtime.get("image_keys") or list(IMAGE_TOPICS)
        with self._lock:
            flags = dict(self._images)
        return all(flags.get(str(key)) for key in keys)

    def _poses_present(self) -> bool:
        cube, bin_pose, _error = self._read_poses()
        return cube is not None and bin_pose is not None

    def _read_poses(self) -> tuple[Any, Any, str]:
        try:
            api = pick_place_api()
            completed = subprocess.run(
                list(api.pose_topic_argv(self._world)),
                capture_output=True,
                text=True,
                timeout=8,
                check=False,
            )
            if completed.returncode != 0:
                detail = (completed.stderr or completed.stdout or "").strip()
                return None, None, detail[:300] or f"exit {completed.returncode}"
            poses = api.parse_pose_text(completed.stdout or "")
            return poses.get(api.CUBE_NAME), poses.get(api.BIN_NAME), ""
        except Exception as exc:
            return None, None, f"pose read failed: {exc}"

    def _mark_window(self) -> None:
        with self._lock:
            self._window = {
                "black": self._guard["black_frame"],
                "stale": self._guard["stale_inference"],
                "samples": len(self._samples_ms),
                "commands": self._policy_commands,
                "forwarded": self._forwarded,
            }

    def _guard_delta(self) -> dict[str, int]:
        with self._lock:
            black = self._guard["black_frame"] - int(self._window["black"])
            stale = self._guard["stale_inference"] - int(self._window["stale"])
        return {"black_frame": max(0, black), "stale_inference": max(0, stale)}

    def _sample_delta(self) -> list[float]:
        with self._lock:
            return list(self._samples_ms[int(self._window["samples"]):])

    def _count_delta(self, key: str, current: int) -> int:
        return max(0, current - int(self._window[key]))

    def _on_runtime(self, msg: Any) -> None:
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError:
            return
        if isinstance(payload, dict):
            self._runtime = payload

    def _on_guard(self, msg: Any) -> None:
        reason = msg.data.strip()
        with self._lock:
            if reason in self._guard:
                self._guard[reason] += 1

    def _on_inference_ms(self, msg: Any) -> None:
        with self._lock:
            self._samples_ms.append(float(msg.data))

    def _on_policy_arm(self, _msg: Any) -> None:
        with self._lock:
            self._policy_commands += 1

    def _on_arm_out(self, _msg: Any) -> None:
        with self._lock:
            if self._control_mode == "vla" and self._arm_mode == "policy":
                self._forwarded += 1

    def _on_control_mode(self, msg: Any) -> None:
        self._control_mode = msg.data.strip().lower()

    def _on_arm_mode(self, msg: Any) -> None:
        self._arm_mode = msg.data.strip().lower()

    def _on_enable(self, msg: Any) -> None:
        self._enable_state = bool(msg.data)

    def _on_image(self, key: str, msg: Any) -> None:
        data = bytes(msg.data)
        if data and any(data):
            with self._lock:
                self._images[key] = True

    def _on_clock(self, _msg: Any) -> None:
        self._clock_seen = True


def _write_prelaunch(directory: Path, reason: str) -> None:
    """Log a refusal that happens before the node exists. Control was not taken."""
    record = refusal_record({}, reason)
    try:
        document = make_mission_document(
            record,
            git_sha_value=git_sha(),
            timestamp_utc=utc_now(),
            world="apartment",
            model_type="not run",
            checkpoint="",
            device="not run",
            budgets_s={"nav": NAV_TIMEOUT_S, "vla": VLA_TIMEOUT_S, "ready": READY_TIMEOUT_S},
            notes=reason,
        )
        write_mission_logs(directory, document)
    except Exception as exc:
        print(f"could not write mission log: {exc}", file=sys.stderr)


def main(args: list[str] | None = None) -> int:
    """Console entry. Writes a log when isolation or ROS is missing."""
    output_dir = _output_dir_from_argv(args)
    if os.environ.get("OHHO_ARM_HARDWARE"):
        reason = "OHHO_ARM_HARDWARE is set. This mission is simulation only."
        _write_prelaunch(output_dir, reason)
        print(reason, file=sys.stderr)
        return 3
    failure = isolation_failure()
    if failure:
        _write_prelaunch(output_dir, failure)
        print(failure, file=sys.stderr)
        return 3
    if rclpy is None:
        reason = "not run: rclpy is not installed"
        _write_prelaunch(output_dir, reason)
        print(reason, file=sys.stderr)
        return 3
    rclpy.init(args=args)
    node = None
    code = 2
    try:
        node = SimMissionDispatch()
        code = node.run()
    except KeyboardInterrupt:
        raise
    except Exception as exc:
        reason = f"{type(exc).__name__}: {exc}"
        _write_prelaunch(output_dir, reason)
        print(reason, file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == "__main__":
    sys.exit(main())
