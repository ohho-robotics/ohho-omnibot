# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Base camera optical frames, and the packages that name them. No ROS install."""

import math
import re
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import export_web_model as export  # noqa: E402

REPO = Path(__file__).resolve().parents[3]
LAUNCH = REPO / "omnibot-ros2" / "omnibot_bringup" / "launch"
STITCHER_PARAMS = REPO / "ros2-bev-stitcher" / "config" / "bev_params_real.yaml"

# Which way each camera looks, in base_footprint (X forward, Y left).
LOOKS = {
    "front": (1.0, 0.0, 0.0),
    "rear": (-1.0, 0.0, 0.0),
    "left": (0.0, 1.0, 0.0),
    "right": (0.0, -1.0, 0.0),
}
FRAMES = {name: f"{name}_camera_optical_frame" for name in LOOKS}


@pytest.fixture(scope="module", params=["false", "true"])
def robot(request):
    """The frames must exist with and without the Gazebo camera sensors."""
    return export._expand_xacro(
        export.DEFAULT_XACRO,
        {**export.WEB_XACRO_ARGS, "minimal_sensors": request.param},
    )


def _matrix(origin):
    x, y, z = (float(part) for part in origin.attrib["xyz"].split())
    roll, pitch, yaw = (float(part) for part in origin.attrib["rpy"].split())
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr, x],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr, y],
            [-sp, cp * sr, cp * cr, z],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def _pose(robot, frame, root):
    """Pose of ``frame`` in ``root``, through fixed joints only."""
    by_child = {
        joint.find("child").attrib["link"]: joint
        for joint in robot.findall("joint")
        if joint.find("child") is not None
    }
    pose = np.eye(4)
    while frame != root:
        joint = by_child[frame]
        assert joint.attrib["type"] == "fixed"
        pose = _matrix(joint.find("origin")) @ pose
        frame = joint.find("parent").attrib["link"]
    return pose


@pytest.mark.parametrize("name", LOOKS)
def test_optical_frame_is_z_forward_y_down(robot, name):
    links = [link.attrib["name"] for link in robot.findall("link")]
    assert links.count(FRAMES[name]) == 1
    pose = _pose(robot, FRAMES[name], "base_footprint")
    right, down, forward = pose[:3, 0], pose[:3, 1], pose[:3, 2]
    # Heading only, so a change of mount pitch does not fail here.
    heading = np.array([forward[0], forward[1], 0.0])
    assert heading / np.linalg.norm(heading) == pytest.approx(LOOKS[name], abs=1e-6)
    assert down[2] < 0.0
    assert right == pytest.approx(np.cross(LOOKS[name], (0.0, 0.0, 1.0)), abs=1e-6)


@pytest.mark.parametrize("name", LOOKS)
def test_optical_frame_shares_the_camera_link_origin(robot, name):
    optical = _pose(robot, FRAMES[name], "base_footprint")
    link = _pose(robot, f"{name}_camera_link", "base_footprint")
    assert optical[:3, 3] == pytest.approx(link[:3, 3])
    # ground 0.070 + plate 0.006 + half of the 0.025 camera body
    assert optical[2, 3] == pytest.approx(0.0885)


def test_stitcher_looks_up_these_frames_from_the_floor(robot):
    params = yaml.safe_load(STITCHER_PARAMS.read_text(encoding="utf-8"))
    params = params["bev_stitcher"]["ros__parameters"]
    pattern = params["tf_frame_pattern"]
    assert {n: pattern.replace("{name}", n) for n in params["camera_names"]} == FRAMES
    # ground_z is measured in base_frame. The floor is z = 0 of base_footprint.
    floor = _pose(robot, params["base_frame"], "base_footprint")[2, 3]
    assert params["ground_z"] + floor == pytest.approx(0.0)


@pytest.mark.parametrize(
    "launch",
    [
        "perception.launch.py",
        "robot_vr_support.py",
        "master/omnibot_pi.launch.py",
        "mobile_manipulation.launch.py",
    ],
)
def test_usb_cam_stamps_images_with_these_frames(launch):
    text = (LAUNCH / launch).read_text(encoding="utf-8")
    if 'f"{name}_camera_optical_frame"' not in text:
        for frame in FRAMES.values():
            assert f'"{frame}"' in text
    assert not re.search(r"camera_(front|rear|left|right)_optical_frame", text)
    # usb_cam 0.8 reads `frame_id`. It ignores `camera_frame_id`.
    assert re.search(r'"frame_id"', text)
