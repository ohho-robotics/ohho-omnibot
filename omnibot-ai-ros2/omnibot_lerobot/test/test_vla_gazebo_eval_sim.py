# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Headless Gazebo plumbing test for the VLA eval. One reference_linear trial.

Skipped unless OMNIBOT_VLA_SIM=1. It checks that cameras reach the policy,
arm commands pass through the mux in policy mode, the 0.15 rad guard stays
active, control returns to teleop, and the eval log validates. It does not
claim the pick-and-place task succeeded.
"""

from __future__ import annotations

import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import pytest

# skipif, not pytest.skip() at import. A module-level skip aborts collection
# of this package when the ROS launch_testing plugin is loaded.
_SIM = os.environ.get("OMNIBOT_VLA_SIM") == "1"
pytestmark = pytest.mark.skipif(
    not _SIM,
    reason="Gazebo VLA plumbing test runs only when OMNIBOT_VLA_SIM=1.",
)

_PKG_DIR = Path(__file__).resolve().parents[1]
_REPO = _PKG_DIR.parents[1]
if str(_PKG_DIR) not in sys.path:
    sys.path.insert(0, str(_PKG_DIR))

import json

from omnibot_lerobot.vla_gazebo_eval import validate_eval_log

if _SIM:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image, JointState
    from std_msgs.msg import Bool, String
else:
    rclpy = None
    Node = object
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None
    Image = JointState = Bool = String = object


def _env(output_dir: Path) -> dict[str, str]:
    env = os.environ.copy()
    env["ROS_LOCALHOST_ONLY"] = "1"
    domain = env.get("ROS_DOMAIN_ID", "")
    try:
        domain_id = int(domain)
    except ValueError:
        domain_id = -1
    if domain != str(domain_id) or domain_id < 0 or domain_id > 232 or domain_id == 30:
        env["ROS_DOMAIN_ID"] = "146"
    env.pop("OHHO_ARM_HARDWARE", None)
    env.pop("CYCLONEDDS_URI", None)
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["GALLIUM_DRIVER"] = "llvmpipe"
    env["QT_QPA_PLATFORM"] = "offscreen"
    env["MESA_GL_VERSION_OVERRIDE"] = "3.3"
    env["PYTHONUNBUFFERED"] = "1"
    engines = str(_REPO / "omnibot-ai-engines")
    env["OMNIBOT_AI_ENGINES"] = engines
    previous = env.get("PYTHONPATH", "")
    env["PYTHONPATH"] = engines if not previous else engines + os.pathsep + previous
    env["OMNIBOT_VLA_EVAL_DIR"] = str(output_dir)
    return env


class _Observer(Node):
    def __init__(self) -> None:
        super().__init__("vla_gazebo_eval_plumbing_observer")
        self.wrist = 0
        self.bev = 0
        self.policy_cmds = 0
        self.forwarded = 0
        self.max_delta = None
        self._last = None
        self.control_mode = ""
        self.arm_mode = ""
        self.enabled = None
        best_effort = QoSProfile(
            depth=5,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.create_subscription(Image, "/camera/wrist/image_raw", self._wrist, 10)
        self.create_subscription(Image, "/camera/base/bev/image_raw", self._bev, 10)
        self.create_subscription(Image, "/camera/wrist/image_raw", self._wrist, best_effort)
        self.create_subscription(Image, "/camera/base/bev/image_raw", self._bev, best_effort)
        self.create_subscription(JointState, "/arm/joint_commands/policy", self._policy, 10)
        self.create_subscription(JointState, "/arm/joint_commands/out", self._out, 10)
        self.create_subscription(String, "/control_mode/active", self._control, 10)
        self.create_subscription(String, "/arm/cmd_mode/active", self._arm, 10)
        self.create_subscription(Bool, "/policy/enable", self._enable, 10)

    def _nonblack(self, msg: Image) -> bool:
        data = bytes(msg.data)
        return bool(data) and any(data)

    def _wrist(self, msg: Image) -> None:
        if self._nonblack(msg):
            self.wrist += 1

    def _bev(self, msg: Image) -> None:
        if self._nonblack(msg):
            self.bev += 1

    def _policy(self, msg: JointState) -> None:
        positions = [float(value) for value in list(msg.position)[:6]]
        self.policy_cmds += 1
        if self._last is not None and len(self._last) == len(positions):
            delta = max(abs(left - right) for left, right in zip(self._last, positions))
            if self.max_delta is None or delta > self.max_delta:
                self.max_delta = delta
        self._last = positions

    def _out(self, _msg: JointState) -> None:
        if self.control_mode == "vla" and self.arm_mode == "policy":
            self.forwarded += 1

    def _control(self, msg: String) -> None:
        self.control_mode = msg.data.strip().lower()

    def _arm(self, msg: String) -> None:
        self.arm_mode = msg.data.strip().lower()

    def _enable(self, msg: Bool) -> None:
        self.enabled = bool(msg.data)


def _stop(proc: subprocess.Popen) -> None:
    if proc.poll() is not None:
        return
    try:
        os.killpg(proc.pid, signal.SIGINT)
    except OSError:
        proc.terminate()
    try:
        proc.wait(timeout=30)
    except subprocess.TimeoutExpired:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except OSError:
            proc.kill()
        proc.wait(timeout=15)


def test_reference_linear_plumbing_eval():
    if shutil.which("ros2") is None or shutil.which("gz") is None:
        pytest.skip("ros2 and gz are required")

    output = Path(tempfile.mkdtemp(prefix="ohh446-vla-"))
    env = _env(output)
    os.environ.update(env)
    log_path = output / "launch.log"
    cmd = [
        "ros2",
        "launch",
        "omnibot_lerobot",
        "vla_gazebo_eval.launch.py",
        "run_eval:=true",
        "plumbing:=true",
        "model_type:=reference_linear",
        "checkpoint:=reference_linear",
        "device:=cpu",
        "trials:=1",
        "seed_start:=446",
        "trial_timeout_s:=8",
        "ready_timeout_s:=240",
        f"output_dir:={output}",
        "task:=pick up the cube and place it in the bin",
        "use_sim_time:=true",
        "gui:=false",
    ]
    log_handle = log_path.open("w", encoding="utf-8")
    proc = subprocess.Popen(
        cmd,
        stdout=log_handle,
        stderr=subprocess.STDOUT,
        env=env,
        start_new_session=True,
    )
    rclpy.init()
    node = _Observer()
    json_path = output / "vla_gazebo_eval.json"
    deadline = time.monotonic() + 540.0
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            if json_path.is_file() and proc.poll() is not None:
                break
        else:
            tail = ""
            if log_path.is_file():
                lines = log_path.read_text(encoding="utf-8", errors="replace").splitlines()
                tail = "\n".join(lines[-80:])
            pytest.fail(f"eval log was not written within 540s\n{tail}")
        for _ in range(30):
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        _stop(proc)
        log_handle.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    assert json_path.is_file(), log_path.read_text(encoding="utf-8", errors="replace")[-4000:]
    document = json.loads(json_path.read_text(encoding="utf-8"))
    errors = validate_eval_log(document)
    assert errors == [], errors
    assert document["run_status"] == "ran", document.get("notes")
    assert document["plumbing"] is True
    assert document["claims_task_success"] is False
    assert document["sim_only"] is True
    assert document["model_type"] == "reference_linear"
    assert document["camera_frames_seen"] is True
    assert document["policy_commands_seen"] > 0
    assert document["policy_commands_forwarded"] > 0
    assert document["guard_active"] is True
    assert document["max_joint_delta_rad"] == 0.15
    observed = document["max_observed_joint_delta_rad"]
    assert observed is None or observed <= 0.15 + 1e-3
    assert document["final_control_mode"] == "teleop"
    assert document["final_policy_enabled"] is False
    assert "does not claim" in document["notes"]
    assert node.wrist > 0
    assert node.bev > 0
    assert node.policy_cmds > 0
    assert node.forwarded > 0
    if node.max_delta is not None:
        assert node.max_delta <= 0.15 + 1e-3
    assert node.control_mode == "teleop"
    assert node.enabled is False
    print(
        "EVIDENCE plumbing "
        f"wrist={node.wrist} bev={node.bev} policy_cmds={node.policy_cmds} "
        f"forwarded={node.forwarded} final_mode={node.control_mode} "
        f"claims_task_success={document['claims_task_success']}",
        flush=True,
    )
