# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Frames the Pi launch gives the depth camera. No ROS needed."""

from pathlib import Path

ROS2 = Path(__file__).resolve().parents[2]
LAUNCH = ROS2 / "omnibot_bringup" / "launch" / "master" / "omnibot_pi.launch.py"
URDF = ROS2 / "omnibot_description" / "urdf" / "omnibot.urdf.xacro"


def test_scan_is_published_in_the_x_forward_mount_frame():
    text = LAUNCH.read_text(encoding="utf-8")
    assert '"output_frame": "depth_camera_link"' in text
    assert '<link name="depth_camera_link">' in URDF.read_text(encoding="utf-8")


def test_astra_tree_is_joined_to_the_mount():
    text = LAUNCH.read_text(encoding="utf-8")
    start = text.index("astra_mount_tf = Node(")
    node = text[start : text.index("# ── 6.", start)]
    assert node.index('"depth_camera_link"') < node.index('"camera_link"')
    assert "            astra_mount_tf,\n" in text
