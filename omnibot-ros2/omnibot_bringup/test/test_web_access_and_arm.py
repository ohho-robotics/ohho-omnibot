# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Who may reach the sim rosbridge, and how web arm targets are stepped."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))

import rosbridge_access as access  # noqa: E402
from web_arm_logic import ArmRamp  # noqa: E402

CODE = "test-pairing-code-0001"


def check(origin, peer="127.0.0.1", uri="/", **kwargs):
    return access.refusal(origin, peer, uri, CODE, environ={}, **kwargs)


def test_access_rules():
    console = access.CONSOLE_ORIGIN
    assert check(None) is None
    assert check(None, "192.168.1.5")[0] == access.CLOSE_UNAUTHORIZED
    assert check(None, "192.168.1.5", allow_native_lan=True) is None
    assert check(console)[0] == access.CLOSE_UNAUTHORIZED
    assert check(console, uri=f"/?token={CODE}") is None
    assert check("https://evil.example", uri=f"/?token={CODE}")[0] == 4403
    assert check("https://evil.example", allow_native_lan=True)[0] == 4403


def test_token_is_saved_once(tmp_path):
    first = access.load_token({}, tmp_path)
    assert len(first) >= 16
    assert access.load_token({}, tmp_path) == first
    assert access.load_token({"OHHO_SIM_TOKEN": CODE}, tmp_path) == CODE


def _ramp():
    ramp = ArmRamp(["a", "b"], max_step_rad=0.05)
    ramp.on_feedback(["a", "b"], [0.0, 0.3])
    return ramp


def test_ramp_steps_to_goal_and_keeps_other_joints():
    ramp = _ramp()
    ramp.on_target(["a"], [0.12])
    assert [ramp.step()[0] for _ in range(3)] == [0.05, 0.1, 0.12]
    assert ramp.step() is None
    ramp.on_target(["a"], [0.0])
    assert ramp.step()[1] == 0.3


def test_ramp_ignores_targets_while_stopped():
    ramp = _ramp()
    ramp.on_target(["a"], [1.0])
    ramp.on_emergency_stop(True)
    ramp.on_target(["a"], [1.0])
    assert ramp.step() is None
    ramp.on_emergency_stop(False)
    assert ramp.step() is None
