# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The level grasp, on a robot model read with xacro."""

import re
from pathlib import Path

import numpy as np
import pytest

xacro = pytest.importorskip("xacro")
from omnibot_autonomy.arm_reach import ARM_JOINTS, ArmReach, OutOfReach  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
XACRO = ROOT / "omnibot_description" / "urdf" / "omnibot.urdf.xacro"
SRDF = ROOT / "omnibot_moveit_config" / "config" / "mecanum_bot.srdf"
# See lidar_joint in the robot model. Heights from the floor.
LIDAR_BEAM_M = 0.322
BASE_LINK_M = 0.073


@pytest.fixture(scope="module")
def reach():
    try:
        return ArmReach(xacro.process_file(str(XACRO)).toxml())
    except Exception as exc:  # No ROS package index in the CPU job.
        if "package" not in str(exc).lower():
            raise
        pytest.skip(f"xacro cannot find the packages: {exc}")


def _named(pose):
    body = re.search(
        rf'<group_state name="{pose}" group="arm">(.*?)</group_state>',
        SRDF.read_text(encoding="utf-8"),
        re.DOTALL,
    ).group(1)
    found = dict(re.findall(r'name="([^"]+)" value="([^"]+)"', body))
    return [float(found[name]) for name in ARM_JOINTS]


def test_a_level_grasp_is_level_and_on_the_spot(reach):
    joints = list(reach.level_grasp((0.40, 0.03, 0.245)).values())
    assert reach.grasp_point(joints) == pytest.approx([0.40, 0.03, 0.245], abs=0.003)
    tool = reach.tool(joints)
    assert abs(tool[2, 2]) < 0.03  # reaches level
    assert abs(tool[2, 1]) > 0.99  # fingers beside the cup


def test_out_of_reach_is_said_and_not_approximated(reach):
    with pytest.raises(OutOfReach):
        reach.level_grasp((0.9, 0.0, 0.25))
    with pytest.raises(OutOfReach):
        reach.level_grasp((0.35, 0.0, 0.76))


def test_the_level_carry_pose_is_level(reach):
    assert abs(reach.tool(_named("carry_level"))[2, 2]) < 0.02


@pytest.mark.parametrize("pose", ["carry", "carry_level"])
def test_folded_fingers_stay_above_the_lidar_beam(reach, pose):
    tip = reach.tool(_named(pose))[2, 3] + BASE_LINK_M
    assert tip > LIDAR_BEAM_M + 0.04
    assert np.isfinite(tip)
