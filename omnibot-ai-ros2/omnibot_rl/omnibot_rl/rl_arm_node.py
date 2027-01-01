#!/usr/bin/env python3
"""Runs the reinforcement-learning pick policy on the arm.

The policy is an ONNX file trained by ``rl_engine.mujoco_arm``. It sees joint
positions, the pose of the object and the place to put it. It sees no camera
image: something else has to find the object. ``rl_object_pose_node`` does that
on the robot, the simulator does it in a scored run.

The arm is moved only while ``arm_cmd_mux`` reports ``rl_arm`` on
``/arm/control_mode/active``, and only with fresh inputs from the area the
policy was trained on. Otherwise nothing is published and the arm driver holds.

Subscribed:
    /arm/joint_states         sensor_msgs/JointState
    /arm/control_mode/active  std_msgs/String
    /rl_arm/target_pose       geometry_msgs/PoseStamped (base_link), the object
    /rl_arm/place_pose        geometry_msgs/PoseStamped (base_link), table level

Published:
    /arm/joint_commands/rl    sensor_msgs/JointState, 20 Hz
    /rl_arm/runtime           std_msgs/String, JSON, latched
    /rl_arm/inference_ms      std_msgs/Float64
"""

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, String

from omnibot_rl import pick_observation as pick
from omnibot_rl.pick_controller import PickController

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


def load_policy(path):
    """Return a function from observation to action. Raises if it does not fit."""
    import onnxruntime

    session = onnxruntime.InferenceSession(path, providers=["CPUExecutionProvider"])
    entry = session.get_inputs()[0]
    if entry.shape[-1] != pick.OBSERVATION_DIM:
        raise ValueError(
            f"the policy reads {entry.shape[-1]} values, this robot sends "
            f"{pick.OBSERVATION_DIM}. Train it with rl_engine.mujoco_arm"
        )
    return lambda view: session.run(None, {entry.name: view})[0]


class RLArmNode(Node):
    def __init__(self):
        super().__init__("rl_arm_node")
        self.declare_parameter("policy_path", "~/models/omnibot_arm_policy.onnx")
        # base_link above base_footprint, in metres (omnibot.urdf.xacro).
        self.declare_parameter("base_link_height", 0.073)
        path = os.path.expanduser(str(self.get_parameter("policy_path").value))
        self._height = float(self.get_parameter("base_link_height").value)
        self._selected = False
        self._controller = None
        error = ""
        try:
            self._controller = PickController(load_policy(path))
            self.get_logger().info(f"Loaded arm policy {path}")
        except Exception as exc:
            error = f"{type(exc).__name__}: {exc}"
            self.get_logger().error(f"No arm policy, the arm will not move: {error}")

        self._out = self.create_publisher(JointState, "/arm/joint_commands/rl", 10)
        self._runtime = self.create_publisher(String, "/rl_arm/runtime", LATCHED)
        self._time = self.create_publisher(Float64, "/rl_arm/inference_ms", 10)
        self.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        self.create_subscription(
            String, "/arm/control_mode/active", self._on_mode, 10
        )
        self.create_subscription(PoseStamped, "/rl_arm/target_pose", self._on_object, 10)
        self.create_subscription(PoseStamped, "/rl_arm/place_pose", self._on_place, 10)
        self.create_timer(1.0 / pick.CONTROL_HZ, self._tick)
        self._runtime.publish(
            String(
                data=json.dumps(
                    {
                        "model_type": "rl_arm",
                        "checkpoint": path,
                        "device": "cpu",
                        "loaded": self._controller is not None,
                        "dummy": False,
                        "error": error,
                        "image_keys": [],
                        "max_joint_delta_rad": pick.MAX_STEP_RAD,
                    }
                )
            )
        )

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_mode(self, msg):
        selected = msg.data == "rl_arm"
        if self._controller is not None and selected != self._selected:
            self._controller.stop()
        self._selected = selected

    def _on_joints(self, msg):
        if self._controller is not None:
            self._controller.on_joints(msg.name, msg.position, self._now())

    def _point(self, msg):
        """Position in base_footprint, or None in another frame."""
        if msg.header.frame_id != "base_link":
            self.get_logger().warn(
                f"pose in {msg.header.frame_id!r} ignored, base_link expected",
                throttle_duration_sec=5.0,
            )
            return None
        p = msg.pose.position
        return p.x, p.y, p.z + self._height

    def _on_object(self, msg):
        point = self._point(msg)
        if point is not None and self._controller is not None:
            q = msg.pose.orientation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            self._controller.on_object(point, yaw, self._now())

    def _on_place(self, msg):
        point = self._point(msg)
        if point is not None and self._controller is not None:
            self._controller.on_place(point, self._now())

    def _tick(self):
        if self._controller is None or not self._selected:
            return
        started = time.monotonic()
        target, problem = self._controller.step(self._now())
        if target is None:
            self.get_logger().warn(
                f"arm not moved: {problem}", throttle_duration_sec=5.0
            )
            return
        self._time.publish(Float64(data=(time.monotonic() - started) * 1000.0))
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(pick.JOINT_NAMES)
        msg.position = target.tolist()
        self._out.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = RLArmNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
