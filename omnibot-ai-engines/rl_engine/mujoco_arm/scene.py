# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""MuJoCo copy of the low pick scene in Gazebo, in base_footprint.

Sizes come from omnibot.urdf.xacro (grasp_fingers:=true) and the pick_place
models. In Gazebo the arm ignores gravity and does not collide with the rest of
the robot, so it does not here either.
"""

from __future__ import annotations

from dataclasses import dataclass

import mujoco
import numpy as np

from omnibot_rl.pick_observation import JOINT_NAMES, JOINT_ORIGINS, TABLE_TOP, rotation

CUBE_HALF = 0.02
CUBE_REST_Z = TABLE_TOP + CUBE_HALF
TIMESTEP = 0.005

# The gripper joint in arm_gripper_link.
_JAW = ((0.0202, 0.0188, -0.0234), (1.5708, 0.0, 0.0))
# (mass, centre of mass) for each moving link.
_MASS = (
    (0.100, (-0.0308, 0.0, -0.0253)),
    (0.103, (-0.0898, -0.0084, 0.0184)),
    (0.104, (-0.0981, 0.0032, 0.0183)),
    (0.079, (-0.0001, -0.0386, 0.0281)),
    (0.137, (0.0002, 0.0002, -0.0252)),
    (0.012, (-0.0016, -0.0300, 0.0193)),
)
# (centre, half size, rpy) of the collision boxes, by link.
_BOXES = (
    (((-0.031, 0.0, -0.025), (0.020, 0.025, 0.020), (0, 0, 0)),),
    (((-0.065, 0.012, 0.018), (0.0625, 0.0175, 0.015), (0, 0, 0)),),
    (((-0.065, -0.032, 0.018), (0.0625, 0.015, 0.014), (0, 0, 0)),),
    (((0.0, -0.028, 0.018), (0.019, 0.0175, 0.020), (0, 0, 0)),),
    (
        ((0.0, 0.0, -0.015), (0.030, 0.020, 0.0275), (0, 0, 0)),
        ((-0.0145, 0.0, -0.075), (0.004, 0.008, 0.030), (0, 0, 0)),
        ((0.0, 0.070, -0.010), (0.0125, 0.010, 0.010), (0, 0.817, -1.436)),
    ),
    (((-0.0056, -0.0596, 0.019), (0.004, 0.025, 0.008), (0, 0, -0.3)),),
)
# Joint speed per radian away from the set point. Fitted to recorded Gazebo runs.
FOLLOW_GAIN = (9.0, 9.0, 9.0, 9.0, 9.0, 7.5)
_SERVO = 20.0


@dataclass(frozen=True)
class Plant:
    """What changes between simulated robots."""

    gain_scale: float = 1.0
    finger_friction: float = 1.5
    cube_mass: float = 0.04
    cube_scale: float = 1.0


def _numbers(values) -> str:
    return " ".join(f"{float(value):.7g}" for value in values)


def _quat(rpy) -> str:
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, rotation(np.array(rpy, dtype=float)).flatten())
    return _numbers(quat)


def xml(plant: Plant = Plant()) -> str:
    origins = (*JOINT_ORIGINS, _JAW)
    body = ""
    for i, ((place, turn), (mass, centre), boxes) in enumerate(zip(origins, _MASS, _BOXES)):
        body += (
            f'<body name="link{i}" pos="{_numbers(place)}" quat="{_quat(turn)}" gravcomp="1">'
            f'<joint name="{JOINT_NAMES[i]}" type="hinge" axis="0 0 1" damping="0.5" armature="0.02"/>'
            f'<inertial pos="{_numbers(centre)}" mass="{mass}" diaginertia="1e-4 1e-4 1e-4"/>'
        )
        for j, (centre_box, half, box_turn) in enumerate(boxes):
            finger = (i, j) in ((4, 1), (5, 0))
            name = {(4, 1): "fixed_finger", (5, 0): "moving_finger"}.get((i, j), f"box{i}_{j}")
            friction = plant.finger_friction if finger else 0.8
            body += (
                f'<geom name="{name}" type="box" size="{_numbers(half)}" pos="{_numbers(centre_box)}" '
                f'quat="{_quat(box_turn)}" contype="1" conaffinity="2" condim="{4 if finger else 3}" '
                f'friction="{friction:.4g} 0.01 0.0001" priority="{1 if finger else 0}" mass="0"/>'
            )
    body += "</body>" * 6
    actuators = "".join(
        f'<general joint="{name}" gainprm="{_SERVO * gain * plant.gain_scale:.6g}" biastype="affine" '
        f'biasprm="0 {-_SERVO * gain * plant.gain_scale:.6g} {-_SERVO:.6g}" forcerange="-10 10"/>'
        for name, gain in zip(JOINT_NAMES, FOLLOW_GAIN)
    )
    half = CUBE_HALF * plant.cube_scale
    walls = "".join(
        f'<geom type="box" pos="{_numbers(place)}" size="{_numbers(size)}" contype="2" conaffinity="3"/>'
        for place, size in (
            ((0, 0, 0.004), (0.09, 0.08, 0.004)),
            ((0.086, 0, 0.04), (0.004, 0.08, 0.04)),
            ((-0.086, 0, 0.04), (0.004, 0.08, 0.04)),
            ((0, 0.076, 0.04), (0.09, 0.004, 0.04)),
            ((0, -0.076, 0.04), (0.09, 0.004, 0.04)),
        )
    )
    return f"""<mujoco model="omnibot_pick">
<compiler angle="radian" autolimits="true" inertiafromgeom="false"/>
<option timestep="{TIMESTEP}" integrator="implicitfast" cone="elliptic" impratio="5" iterations="20"/>
<size memory="1M"/>
<worldbody>
<geom name="table" type="box" pos="0.5075 0 {TABLE_TOP / 2}" size="0.275 0.45 {TABLE_TOP / 2}"
 contype="2" conaffinity="3" friction="1 0.005 0.0001"/>
<geom name="floor" type="plane" size="3 3 0.1" contype="2" conaffinity="3"/>
<body name="bin" mocap="true" pos="0.357 0.15 {TABLE_TOP}">{walls}</body>
<body name="cube" pos="0.357 -0.15 {CUBE_REST_Z}"><freejoint name="cube"/>
<inertial pos="0 0 0" mass="{plant.cube_mass:.5g}" diaginertia="{_numbers([plant.cube_mass * (2 * half) ** 2 / 6] * 3)}"/>
<geom name="cube" type="box" size="{_numbers([half] * 3)}" contype="2" conaffinity="3" condim="4"
 friction="1 0.01 0.0001"/></body>
{body}
</worldbody>
<actuator>{actuators}</actuator>
</mujoco>"""


def build(plant: Plant = Plant()) -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(xml(plant))
