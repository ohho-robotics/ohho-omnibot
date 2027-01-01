# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Warn that the learned policy's pick is about to fail. Moves nothing.

Publishes /policy/warning (std_msgs/String, JSON, latched):
  {"loaded", "error", "active", "risk", "limit", "warning", "warned_at_s", "trained_on"}

``model_path`` is the exported world model. ``record_dir`` saves every try as
try-NNN.npz for training. Either can be empty.
"""

from __future__ import annotations

import json
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Bool, String

from omnibot_lerobot.pick_warning import PickWarning
from omnibot_lerobot.trial_video import to_bgr
from omnibot_lerobot.try_sampler import TryRecord, TrySampler
from omnibot_lerobot.vr_action import JOINT_NAMES, positions_for_joints

IMAGE_TOPICS = {
    "observation.images.wrist": "/camera/wrist/image_raw",
    "observation.images.bev": "/camera/base/bev/image_raw",
}


class PickWarningNode(Node):
    def __init__(self) -> None:
        super().__init__("pick_warning_node")
        self.declare_parameter("model_path", "")
        self.declare_parameter("record_dir", "")
        self._sampler = TrySampler()
        self._record: TryRecord | None = None
        self._tries = 0
        folder = str(self.get_parameter("record_dir").value).strip()
        self._folder = Path(folder) if folder else None
        if self._folder:
            self._folder.mkdir(parents=True, exist_ok=True)
        self._model, self._error = None, ""
        path = str(self.get_parameter("model_path").value).strip()
        if path:
            try:
                self._model = PickWarning(path)
            except Exception as exc:
                self._error = f"the warning model did not load: {exc}"
                self.get_logger().error(self._error)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self._pub = self.create_publisher(String, "/policy/warning", latched)
        self.create_subscription(Bool, "/policy/enable", self._on_enable, 10)
        self.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        self.create_subscription(
            JointState, "/arm/joint_commands/policy", self._on_command, 10
        )
        for camera, topic in IMAGE_TOPICS.items():
            self.create_subscription(
                Image, topic, lambda msg, key=camera: self._on_image(key, msg), 1
            )
        self.create_timer(0.05, self._tick)
        self._publish()

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_enable(self, msg: Bool) -> None:
        was_on = self._sampler.running
        if self._sampler.on_enable(msg.data):
            self._record = TryRecord() if self._folder else None
            if self._model:
                self._model.reset()
            self._publish()
        elif was_on and not self._sampler.running:
            self._finish()

    def _finish(self) -> None:
        self._tries += 1
        if self._record is not None:
            path = self._folder / f"try-{self._tries:03d}.npz"
            count = self._record.save(path)
            self._record = None
            self.get_logger().info(f"recorded {path.name} with {count} samples")
        if self._model and self._model.risk is not None:
            at = self._model.warned_at
            self.get_logger().info(
                f"try {self._tries} "
                + ("no warning" if at is None else f"warned at {at:.1f} s")
            )
        self._publish()

    def _on_joints(self, msg: JointState) -> None:
        found = positions_for_joints(list(msg.name), list(msg.position), JOINT_NAMES)
        if found is not None:
            self._sampler.on_joints(found, self._now())

    def _on_command(self, msg: JointState) -> None:
        found = positions_for_joints(list(msg.name), list(msg.position), JOINT_NAMES)
        if found is not None:
            self._sampler.on_command(found)

    def _on_image(self, camera: str, msg: Image) -> None:
        frame = to_bgr(msg.encoding, msg.width, msg.height, msg.step, bytes(msg.data))
        self._sampler.on_image(camera, frame, self._now())

    def _tick(self) -> None:
        sample = self._sampler.sample(self._now())
        if sample is None:
            return
        if self._record is not None:
            self._record.add(sample)
        if self._model is None:
            return
        try:
            self._model.step(sample)
        except Exception as exc:
            self._model, self._error = None, f"the warning model stopped: {exc}"
            self.get_logger().error(self._error)
        self._publish()

    def _publish(self) -> None:
        model = self._model
        on = self._sampler.running
        at = model.warned_at if model and on else None
        state = {
            "loaded": model is not None,
            "error": self._error,
            "active": on,
            "risk": round(model.risk, 3) if model and on and model.risk is not None else None,
            "limit": round(model.limit, 3) if model else None,
            "warning": at is not None,
            "warned_at_s": None if at is None else round(at, 1),
            "trained_on": model.trained_on if model else "",
        }
        self._pub.publish(String(data=json.dumps(state)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickWarningNode()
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
