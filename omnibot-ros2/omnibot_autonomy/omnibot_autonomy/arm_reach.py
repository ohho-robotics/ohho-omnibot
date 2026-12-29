"""Where the arm's joints must be to hold the tool in a given place. No ROS.

The arm has five joints, so it cannot reach a full position and orientation.
What a cup needs is less than that: the tool at a point, level, and turned so
the fingers close from the sides. The direction it reaches in is whatever the
shoulder gives. MoveIt's solver for this arm ignores orientation altogether,
which would tip the cup, so the joints are worked out here. MoveIt still plans
the motion and checks it for collisions.
"""

import xml.etree.ElementTree as ET

import numpy as np

ARM_JOINTS = (
    "arm_shoulder_pan",
    "arm_shoulder_lift",
    "arm_elbow_flex",
    "arm_wrist_flex",
    "arm_wrist_roll",
)
BASE_LINK = "base_link"
TOOL_LINK = "arm_gripper_frame_link"
# Middle of the open fingers, seen from the tool frame. The tool frame sits on
# the tip of the fixed finger.
GRASP_IN_TOOL = np.array([-0.019, 0.0, -0.022])
# arm_params.yaml stops these joints earlier than the robot model does.
DRIVER_LIMIT_RAD = 1.57
LIMIT_MARGIN_RAD = 0.02
POSITION_TOLERANCE_M = 0.003
ANGLE_TOLERANCE_RAD = 0.03
# A metre of position error counts as much as this many radians of tilt.
METRES_TO_RADIANS = 10.0


class OutOfReach(ValueError):
    """The arm cannot hold the tool level at that point."""


def _rotation(axis, angle):
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    k = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + s * k + (1.0 - c) * (k @ k)


def _vector(text, default):
    return np.array([float(part) for part in (text or default).split()])


def _origin(joint):
    element = joint.find("origin")
    attributes = element.attrib if element is not None else {}
    roll, pitch, yaw = _vector(attributes.get("rpy"), "0 0 0")
    transform = np.eye(4)
    transform[:3, :3] = (
        _rotation((0, 0, 1), yaw) @ _rotation((0, 1, 0), pitch) @ _rotation((1, 0, 0), roll)
    )
    transform[:3, 3] = _vector(attributes.get("xyz"), "0 0 0")
    return transform


class ArmReach:
    """Forward and inverse kinematics of the arm, read from the robot model."""

    def __init__(self, urdf_text):
        joints = {
            joint.find("child").get("link"): joint
            for joint in ET.fromstring(urdf_text).findall("joint")
        }
        chain = []
        link = TOOL_LINK
        while link != BASE_LINK:
            if link not in joints:
                raise ValueError(f"no joint leads from {BASE_LINK} to {link}")
            chain.append(joints[link])
            link = joints[link].find("parent").get("link")
        self._chain = []
        limits = {}
        for joint in reversed(chain):
            name = joint.get("name")
            axis = None
            if joint.get("type") != "fixed":
                axis = _vector(joint.find("axis").get("xyz"), "1 0 0")
                limit = joint.find("limit")
                limits[name] = (float(limit.get("lower")), float(limit.get("upper")))
            self._chain.append((name, _origin(joint), axis))
        moving = tuple(name for name, _, axis in self._chain if axis is not None)
        if moving != ARM_JOINTS:
            raise ValueError(f"unexpected arm joints {moving}")
        for name in ("arm_shoulder_lift", "arm_elbow_flex", "arm_wrist_flex"):
            low, high = limits[name]
            limits[name] = (max(low, -DRIVER_LIMIT_RAD), min(high, DRIVER_LIMIT_RAD))
        low, high = np.array([limits[name] for name in ARM_JOINTS]).T
        self._low, self._high = low + LIMIT_MARGIN_RAD, high - LIMIT_MARGIN_RAD

    def tool(self, values):
        """4x4 pose of the tool in ``base_link``."""
        pose = np.eye(4)
        angles = iter(values)
        for _, origin, axis in self._chain:
            pose = pose @ origin
            if axis is not None:
                turn = np.eye(4)
                turn[:3, :3] = _rotation(axis, next(angles))
                pose = pose @ turn
        return pose

    def grasp_point(self, values):
        """Where a gripped object's centre is, in ``base_link``."""
        pose = self.tool(values)
        return pose[:3, 3] + pose[:3, :3] @ GRASP_IN_TOOL

    def _error(self, values, target, side):
        pose = self.tool(values)
        reach, across = pose[:3, 2], pose[:3, 1]
        return np.concatenate(
            [
                (self.grasp_point(values) - target) * METRES_TO_RADIANS,
                [reach[2]],  # level
                (across - np.array([0.0, 0.0, side]))[:2],  # fingers beside the cup
            ]
        )

    def level_grasp(self, point, near=None):
        """Joints that put the middle of the fingers at ``point``, level, fingers to the sides.

        ``near`` prefers the solution closest to these joint values.
        """
        target = np.asarray(point, dtype=float)
        best = None
        for side in (1.0, -1.0):
            for lift in (-1.0, -0.3, 0.4):
                for elbow in (1.2, 0.4):
                    seed = np.array(
                        [
                            -np.arctan2(target[1], target[0]),
                            lift,
                            elbow,
                            -lift - elbow,
                            -side * np.pi / 2,
                        ]
                    )
                    values = self._solve(seed, target, side)
                    if values is None:
                        continue
                    cost = np.abs(values - (seed * 0 if near is None else near)).max()
                    if best is None or cost < best[0]:
                        best = (cost, values)
        if best is None:
            raise OutOfReach(
                "the arm cannot reach x={:.2f} y={:.2f} z={:.2f} with a level "
                "gripper".format(*target)
            )
        return dict(zip(ARM_JOINTS, (float(value) for value in best[1])))

    def _solve(self, values, target, side):
        values = np.clip(values, self._low, self._high)
        for _ in range(40):
            error = self._error(values, target, side)
            if (
                np.linalg.norm(error[:3]) < POSITION_TOLERANCE_M * METRES_TO_RADIANS / 10
                and np.abs(error[3:]).max() < ANGLE_TOLERANCE_RAD / 10
            ):
                break
            jacobian = np.empty((error.size, values.size))
            for index in range(values.size):
                step = values.copy()
                step[index] += 1e-5
                jacobian[:, index] = (self._error(step, target, side) - error) / 1e-5
            damped = jacobian.T @ jacobian + 1e-4 * np.eye(values.size)
            move = np.linalg.solve(damped, -jacobian.T @ error)
            moved = np.clip(values + np.clip(move, -0.3, 0.3), self._low, self._high)
            if np.abs(moved - values).max() < 1e-6:
                break  # Stuck, usually against a joint limit.
            values = moved
        if np.linalg.norm(self.grasp_point(values) - target) > POSITION_TOLERANCE_M:
            return None
        if np.abs(self._error(values, target, side)[3:]).max() > ANGLE_TOLERANCE_RAD:
            return None
        return values
