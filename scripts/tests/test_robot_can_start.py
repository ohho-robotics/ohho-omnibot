# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Faults that stopped the real robot from starting or mapping. No ROS needed."""

import re
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
ROS2 = ROOT / "omnibot-ros2"


def _git(*args):
    return subprocess.run(
        ["git", "-C", str(ROOT), *args], check=True, capture_output=True, text=True
    ).stdout.splitlines()


def test_node_scripts_are_executable_in_git():
    """colcon --symlink-install links to these files, so ros2 launch sees their mode."""
    wrong = []
    for line in _git("ls-files", "-s", "omnibot-ros2"):
        mode, _, _, path = line.split(None, 3)
        if mode == "100644" and re.search(r"/scripts/[^/]+\.py$", path):
            if (ROOT / path).read_bytes().startswith(b"#!"):
                wrong.append(path)
    assert not wrong, f"run git update-index --chmod=+x on {wrong}"


def test_odometry_moves_the_urdf_root():
    """A TF frame has one parent, so odom must attach to the root of the URDF."""
    xacro = ET.parse(ROS2 / "omnibot_description/urdf/omnibot.urdf.xacro").getroot()
    children = {child.get("link") for child in xacro.iter("child")}
    assert "base_link" in children
    assert "base_footprint" not in children

    config = ROS2 / "omnibot_navigation/config"
    ekf = yaml.safe_load((config / "robot_localization.yaml").read_text(encoding="utf-8"))
    slam = yaml.safe_load((config / "slam_toolbox_params.yaml").read_text(encoding="utf-8"))
    assert ekf["ekf_filter_node"]["ros__parameters"]["base_link_frame"] == "base_footprint"
    assert slam["slam_toolbox"]["ros__parameters"]["base_frame"] == "base_footprint"

    driver = ROS2 / "omnibot_driver/scripts/yahboom_controller_node.py"
    assert 'ts.child_frame_id = "base_footprint"' in driver.read_text(encoding="utf-8")


def test_slam_toolbox_is_activated():
    """slam_toolbox is a lifecycle node on Jazzy. A plain Node publishes no /map."""
    found = 0
    for path in ROS2.glob("*/launch/**/*.py"):
        text = path.read_text(encoding="utf-8")
        for match in re.finditer(r"(\w+)\(\s*(?:[^()]*\n)?[^()]*package=\"slam_toolbox\"", text):
            found += 1
            assert match.group(1) == "LifecycleNode", path.name
            assert "autostart" in text, path.name
    assert found >= 2


def test_documented_launch_commands_have_no_folder():
    """ros2 launch takes a file name. master/<file> is reported as not found."""
    hits = subprocess.run(
        ["git", "-C", str(ROOT), "grep", "-nE", r"ros2 launch [a-z0-9_]+ [a-z0-9_]+/", "--", "*.md", "*.py"],
        capture_output=True, text=True,
    ).stdout
    assert not hits, hits
