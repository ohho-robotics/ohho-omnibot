#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Record a sim navigation run: chase camera beside the map with the plan.

Simulation only. Subscribes, never publishes. One frame is taken every
0.1 s of simulation time and written at 30 fps, so playback is 3x.

    python3 scripts/record_path_demo.py --out /tmp/demo.mp4 --last return-bench
"""

from __future__ import annotations

import argparse
import json
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

SIM_STEP_S = 0.1
FPS = 30.0
CAM_W, CAM_H = 960, 540
MAP_W = 540
TERMINAL = ("done", "failed", "skipped")


class Recorder(Node):
    def __init__(self, out: str, last_subtask: str) -> None:
        super().__init__(
            "path_demo_recorder",
            parameter_overrides=[Parameter("use_sim_time", value=True)],
        )
        self.last_subtask = last_subtask
        self.writer = cv2.VideoWriter(
            out, cv2.VideoWriter_fourcc(*"mp4v"), FPS, (CAM_W + MAP_W, CAM_H)
        )
        if not self.writer.isOpened():
            raise RuntimeError(f"cannot open video writer for {out}")
        self.camera = None
        self.grid = None
        self.plan: list[tuple[float, float]] = []
        self.trail: list[tuple[float, float]] = []
        self.status = "starting"
        self.frames = 0
        self.finished_at = None
        self.tf = Buffer()
        # TF gets its own thread. Sharing one with the image and clock
        # callbacks let the drawn pose fall far behind the robot.
        self.listener = TransformListener(self.tf, self, spin_thread=True)
        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Image, "/sim/chase_cam/image_raw", self.on_image, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.create_subscription(Path, "/plan", self.on_plan, 10)
        self.create_subscription(String, "/ohho/mission/events", self.on_event, 10)
        self.create_timer(SIM_STEP_S, self.on_tick)

    def on_image(self, msg: Image) -> None:
        if msg.encoding not in ("rgb8", "bgr8"):
            return
        data = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        image = data[:, : msg.width * 3].reshape(msg.height, msg.width, 3)
        self.camera = image[:, :, ::-1].copy() if msg.encoding == "rgb8" else image.copy()

    def on_map(self, msg: OccupancyGrid) -> None:
        self.grid = msg

    def on_plan(self, msg: Path) -> None:
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def on_event(self, msg: String) -> None:
        try:
            event = json.loads(msg.data)
        except ValueError:
            return
        task, status = event.get("subtaskId"), event.get("status")
        if not task or not status:
            return
        self.status = f"{task}: {status}"
        if task == self.last_subtask and status in TERMINAL:
            self.finished_at = time.monotonic()

    def map_panel(self) -> np.ndarray:
        panel = np.full((CAM_H, MAP_W, 3), 40, np.uint8)
        grid = self.grid
        if grid is None:
            return panel
        info = grid.info
        cells = np.array(grid.data, np.int16).reshape(info.height, info.width)
        image = np.full(cells.shape, 130, np.uint8)
        image[(cells >= 0) & (cells < 50)] = 245
        image[cells >= 50] = 30
        scale = min(MAP_W / info.width, CAM_H / info.height)
        size = (int(info.width * scale), int(info.height * scale))
        view = cv2.resize(np.flipud(image), size, interpolation=cv2.INTER_NEAREST)
        view = cv2.cvtColor(view, cv2.COLOR_GRAY2BGR)

        def pixel(x: float, y: float) -> tuple[int, int]:
            column = (x - info.origin.position.x) / info.resolution
            row = info.height - (y - info.origin.position.y) / info.resolution
            return int(column * scale), int(row * scale)

        for points, colour, width in ((self.plan, (230, 120, 0), 3), (self.trail, (0, 140, 255), 2)):
            if len(points) > 1:
                line = np.array([pixel(*p) for p in points], np.int32)
                cv2.polylines(view, [line], False, colour, width, cv2.LINE_AA)
        if self.trail:
            cv2.circle(view, pixel(*self.trail[-1]), 7, (0, 0, 220), -1, cv2.LINE_AA)
        x0, y0 = (MAP_W - size[0]) // 2, (CAM_H - size[1]) // 2
        panel[y0 : y0 + size[1], x0 : x0 + size[0]] = view
        return panel

    def on_tick(self) -> None:
        try:
            transform = self.tf.lookup_transform("map", "base_link", rclpy.time.Time())
            position = transform.transform.translation
            self.trail.append((position.x, position.y))
        except TransformException:
            pass
        # Start once the mission has begun, so start-up time is not recorded.
        if self.camera is None or self.status == "starting":
            return
        camera = cv2.resize(self.camera, (CAM_W, CAM_H))
        panel = self.map_panel()
        for image, text, origin in (
            (camera, "SIMULATION (Gazebo)  3x speed", (16, 32)),
            (camera, self.status, (16, CAM_H - 18)),
            (panel, "planned (blue)  driven (orange)", (10, 24)),
        ):
            cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(image, text, origin, cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1, cv2.LINE_AA)
        self.writer.write(np.hstack((camera, panel)))
        self.frames += 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", default="/tmp/path-demo.mp4")
    parser.add_argument("--last", default="return-bench", help="last subtask id")
    parser.add_argument("--timeout", type=float, default=900.0, help="wall seconds")
    args = parser.parse_args()
    rclpy.init()
    node = Recorder(args.out, args.last)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    deadline = time.monotonic() + args.timeout
    try:
        while rclpy.ok() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.2)
            if node.finished_at and time.monotonic() - node.finished_at > 3.0:
                break
    except KeyboardInterrupt:
        pass
    finally:
        node.writer.release()
    end = tuple(round(v, 2) for v in node.trail[-1]) if node.trail else None
    print(f"RECORDED frames={node.frames} out={args.out} status={node.status!r} end_xy={end}")
    return 0 if node.frames else 1


if __name__ == "__main__":
    raise SystemExit(main())
