#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Send Nav2 to named waypoints and report time-to-goal.

    ros2 run omnibot_navigation go_to_waypoint.py kitchen
    ros2 run omnibot_navigation go_to_waypoint.py kitchen desk door --timeout 60

Waypoints come from config/waypoints.yaml (map frame). For each name the tool
waits until Nav2 is actually up (lifecycle, AMCL pose, both costmaps), sends a
NavigateToPose goal, and checks /odom against the tolerances below. In the
Gazebo planar-drive sim /odom is the exact world pose and the saved map frame
equals the world frame, so /odom is ground truth (maps/README.md).

Time-to-goal is measured on the node clock from goal acceptance to the Nav2
result. With --use-sim-time that is Gazebo simulation time (the default for the
sim). The ground-truth pose is the /odom sample from the moment that result
arrives; the base is then commanded to zero velocity so a later sample is not
what the tolerance check uses. The run fails if Nav2 does not succeed in
--timeout seconds, or if it succeeds but that pose is outside the tolerances.
An abort (status 6) before the base has moved is retried once and logged as
`NAV_RETRY`. One `NAV_RESULT {json}` line is printed per waypoint, and appended
to --results-file when given. Exit code 0 only if every waypoint passed.
"""

from __future__ import annotations

import argparse
import json
import sys
import time

import rclpy
import rclpy.utilities
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from nav_goal_policy import (
    AMCL_POSE_TOPIC,
    CMD_VEL_TOPIC,
    GLOBAL_COSTMAP_TOPIC,
    LOCAL_COSTMAP_TOPIC,
    NAV2_STATUS_ABORTED,
    NAV2_STATUS_SUCCEEDED,
    SETTLE_AFTER_READY_SIM_S,
    classify_completed_goal,
    costmap_populated,
    motion_from_start,
    pose_errors,
    pose_scored_for_tolerance,
    ready_to_send_goal,
    should_retry_abort,
)
from waypoint_loader import (
    Waypoint,
    load_waypoint_file,
    resolve_waypoint_path,
    yaw_from_quaternion,
)

# The policy module intentionally does not import action_msgs. Fail at import
# if those status codes ever diverge from the ROS message.
assert GoalStatus.STATUS_SUCCEEDED == NAV2_STATUS_SUCCEEDED
assert GoalStatus.STATUS_ABORTED == NAV2_STATUS_ABORTED

# Independent check against ground truth, looser than Nav2's own goal checker
# (config/nav2_params.yaml general_goal_checker) to allow for localisation error.
GOAL_XY_TOLERANCE_M = 0.30
GOAL_YAW_TOLERANCE_RAD = 0.50
DEFAULT_TIMEOUT_S = 60.0
START_POSE_TOLERANCE_M = 0.15
# Lidar proximity proxy for regression reporting (not Gazebo contact events).
COLLISION_SCAN_RANGE_M = 0.20

LIFECYCLE_MANAGERS = (
    "lifecycle_manager_localization/is_active",
    "lifecycle_manager_navigation/is_active",
)


class WaypointGoalClient(Node):
    def __init__(self, use_sim_time: bool = True):
        super().__init__(
            "go_to_waypoint",
            parameter_overrides=[
                Parameter("use_sim_time", Parameter.Type.BOOL, use_sim_time)
            ],
        )
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.odom = None
        self._amcl_pose = None
        self._costmap_grids = {"global": None, "local": None}
        self._collision_proximity_hits = 0
        self._track_collisions = False
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, AMCL_POSE_TOPIC, self._on_amcl_pose, latched
        )
        self.create_subscription(
            OccupancyGrid, GLOBAL_COSTMAP_TOPIC, self._on_global_costmap, latched
        )
        self.create_subscription(
            OccupancyGrid, LOCAL_COSTMAP_TOPIC, self._on_local_costmap, latched
        )
        self.cmd_pub = self.create_publisher(Twist, CMD_VEL_TOPIC, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _on_odom(self, msg: Odometry):
        self.odom = msg

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped):
        self._amcl_pose = msg

    def _on_global_costmap(self, msg: OccupancyGrid):
        self._costmap_grids["global"] = msg

    def _on_local_costmap(self, msg: OccupancyGrid):
        self._costmap_grids["local"] = msg

    def _on_scan(self, msg: LaserScan):
        if not self._track_collisions:
            return
        for range_m in msg.ranges:
            if msg.range_min < range_m < COLLISION_SCAN_RANGE_M:
                self._collision_proximity_hits += 1
                break

    # -- helpers ---------------------------------------------------------
    def spin_for(self, seconds_wall: float):
        end = time.monotonic() + seconds_wall
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def sim_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def ground_truth(self):
        """(x, y, yaw) from /odom, or None before the first message."""
        if self.odom is None:
            return None
        pose = self.odom.pose.pose
        q = pose.orientation
        return (
            pose.position.x,
            pose.position.y,
            yaw_from_quaternion(q.x, q.y, q.z, q.w),
        )

    def _map_tf_ready(self) -> bool:
        try:
            self.tf_buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except TransformException:
            return False
        return True

    def _grid_ready(self, which: str) -> bool:
        msg = self._costmap_grids[which]
        if msg is None:
            return False
        return costmap_populated(int(msg.info.width), int(msg.info.height), len(msg.data))

    def wait_until_ready(self, timeout_wall_s: float = 180.0) -> bool:
        """Sim clock, /odom, map TF, lifecycle, AMCL pose, both costmaps, then settle.

        The settle is SETTLE_AFTER_READY_SIM_S of simulation time. CI was sending
        the goal in the same tick the lifecycle managers became active, and
        compute_path_to_pose then aborted before the base moved.
        """
        deadline = time.monotonic() + timeout_wall_s
        services = [self.create_client(Trigger, name) for name in LIFECYCLE_MANAGERS]
        ready_since = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.sim_seconds() <= 0.0 or self.odom is None:
                ready_since = None
                continue
            if not self._map_tf_ready() or not self.client.server_is_ready():
                ready_since = None
                continue
            if (
                self._amcl_pose is None
                or not self._grid_ready("global")
                or not self._grid_ready("local")
            ):
                ready_since = None
                continue
            if not all(self._is_active(service) for service in services):
                ready_since = None
                continue
            now = self.sim_seconds()
            if ready_since is None:
                ready_since = now
            if ready_to_send_goal(
                sim_time_s=now,
                have_odom=True,
                have_map_tf=True,
                action_server_ready=True,
                lifecycle_active=True,
                have_amcl_pose=True,
                global_costmap_populated=True,
                local_costmap_populated=True,
                ready_since_sim_s=ready_since,
                settle_s=SETTLE_AFTER_READY_SIM_S,
            ):
                return True
        return False

    def _is_active(self, service) -> bool:
        if not service.service_is_ready():
            return False
        future = service.call_async(Trigger.Request())
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
        return bool(future.done() and future.result() and future.result().success)

    def _command_zero_velocity(self):
        """Publish zero /cmd_vel so the base does not coast after the result."""
        twist = Twist()
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            self.cmd_pub.publish(twist)
            rclpy.spin_once(self, timeout_sec=0.02)

    def _write_pose_fields(self, result: dict, waypoint: Waypoint, truth):
        if truth is None:
            result["final_error_xy_m"] = None
            result["final_error_yaw_rad"] = None
            return None, None
        result["final_pose"] = {
            "x": round(truth[0], 3),
            "y": round(truth[1], 3),
            "yaw": round(truth[2], 3),
        }
        xy, yaw = pose_errors(
            truth[0], truth[1], truth[2], waypoint.x, waypoint.y, waypoint.yaw
        )
        result["final_error_xy_m"] = round(xy, 3)
        result["final_error_yaw_rad"] = round(yaw, 3)
        return xy, yaw

    def _set_moved(self, result: dict, start, truth):
        start_xy = None if start is None else start[:2]
        pose_xy = None if truth is None else truth[:2]
        moved = motion_from_start(start_xy, pose_xy)
        result["moved_m"] = None if moved is None else round(moved, 3)

    # -- one goal --------------------------------------------------------
    def navigate_to(self, waypoint: Waypoint, timeout_s: float = DEFAULT_TIMEOUT_S):
        """Navigate to ``waypoint``. Retry once if Nav2 aborts before any motion."""
        result = self._navigate_once(waypoint, timeout_s)
        if not should_retry_abort(
            status=result.get("nav2_status"),
            moved_m=result.get("moved_m"),
            retries_used=0,
        ):
            return result
        self._log_retry(result)
        retried = self._navigate_once(waypoint, timeout_s)
        retried["retried_after_abort"] = True
        retried["prior_attempt"] = {
            "nav2_status": result.get("nav2_status"),
            "elapsed_sim_s": result.get("elapsed_sim_s"),
            "moved_m": result.get("moved_m"),
            "reason": result.get("reason"),
        }
        return retried

    def _log_retry(self, prior: dict):
        payload = {
            "waypoint": prior.get("waypoint"),
            "attempt": 1,
            "prior_nav2_status": prior.get("nav2_status"),
            "prior_elapsed_sim_s": prior.get("elapsed_sim_s"),
            "moved_m": prior.get("moved_m"),
            "reason": "Nav2 aborted before the robot moved; retrying once",
        }
        print(f"NAV_RETRY {json.dumps(payload, sort_keys=True)}", flush=True)

    def _navigate_once(self, waypoint: Waypoint, timeout_s: float):
        result = {
            "waypoint": waypoint.name,
            "goal": {"x": waypoint.x, "y": waypoint.y, "yaw": round(waypoint.yaw, 4)},
            "timeout_s": timeout_s,
            "xy_tolerance_m": GOAL_XY_TOLERANCE_M,
            "yaw_tolerance_rad": GOAL_YAW_TOLERANCE_RAD,
            "success": False,
            "reason": "",
        }
        start = self.ground_truth()
        if start is not None:
            result["start_pose"] = {
                "x": round(start[0], 3),
                "y": round(start[1], 3),
                "yaw": round(start[2], 3),
            }

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = waypoint.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = waypoint.x
        goal.pose.pose.position.y = waypoint.y
        goal.pose.pose.position.z = waypoint.z
        goal.pose.pose.orientation.x = waypoint.qx
        goal.pose.pose.orientation.y = waypoint.qy
        goal.pose.pose.orientation.z = waypoint.qz
        goal.pose.pose.orientation.w = waypoint.qw

        send_future = self.client.send_goal_async(goal)
        wall_start = time.monotonic()
        while not send_future.done() and time.monotonic() - wall_start < 15.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not send_future.done():
            result["reason"] = "goal request timed out"
            return result
        handle = send_future.result()
        if not handle.accepted:
            result["reason"] = "goal rejected by Nav2"
            return result

        self._collision_proximity_hits = 0
        self._track_collisions = True
        sim_start = self.sim_seconds()
        wall_start = time.monotonic()
        result_future = handle.get_result_async()
        # Wall guard only (sim-time limit is timeout_s). Headless CI can run <<1x RTF.
        wall_limit = max(12.0 * timeout_s, timeout_s + 540.0)
        timed_out = False
        while not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.sim_seconds() - sim_start > timeout_s:
                timed_out = True
                break
            if time.monotonic() - wall_start > wall_limit:
                timed_out = True
                result["reason"] = "wall-clock guard hit (sim clock stalled?)"
                break

        self._track_collisions = False
        result["collision_proximity_hits"] = self._collision_proximity_hits
        if timed_out:
            cancel = handle.cancel_goal_async()
            end = time.monotonic() + 5.0
            while not cancel.done() and time.monotonic() < end:
                rclpy.spin_once(self, timeout_sec=0.05)
            elapsed = self.sim_seconds() - sim_start
            result["time_to_goal_s"] = None
            result["elapsed_sim_s"] = round(elapsed, 2)
            result["reason"] = result["reason"] or f"not reached within {timeout_s:.0f} s"
            result["pose_sample"] = "timeout"
            truth = self.ground_truth()
            self._write_pose_fields(result, waypoint, truth)
            self._set_moved(result, start, truth)
            self._command_zero_velocity()
            return result

        sim_elapsed = self.sim_seconds() - sim_start
        wall_elapsed = time.monotonic() - wall_start
        wrapped = result_future.result()
        status = wrapped.status
        result["nav2_status"] = status
        result["time_to_goal_s"] = round(sim_elapsed, 2)
        result["wall_time_s"] = round(wall_elapsed, 2)
        result["realtime_factor"] = (
            round(sim_elapsed / wall_elapsed, 2) if wall_elapsed > 0 else None
        )
        # Score the pose from this instant. Stopping the base afterwards can
        # coast /odom a few millimetres, which is enough to cross 0.30 m.
        pose_at_result = self.ground_truth()
        self._command_zero_velocity()
        scored = pose_scored_for_tolerance(pose_at_result, self.ground_truth())
        result["pose_sample"] = "nav2_result"
        xy, yaw = self._write_pose_fields(result, waypoint, scored)
        self._set_moved(result, start, scored)
        score = classify_completed_goal(
            status=status,
            sim_elapsed_s=sim_elapsed,
            timeout_s=timeout_s,
            error_xy_m=xy,
            error_yaw_rad=yaw,
            xy_tolerance_m=GOAL_XY_TOLERANCE_M,
            yaw_tolerance_rad=GOAL_YAW_TOLERANCE_RAD,
        )
        result["final_error_xy_m"] = score.error_xy_m
        result["final_error_yaw_rad"] = score.error_yaw_rad
        result["success"] = score.success
        result["reason"] = score.reason
        if score.clear_time_to_goal:
            result["time_to_goal_s"] = None
            result["elapsed_sim_s"] = round(sim_elapsed, 2)
        return result


def emit(result: dict, results_file: str | None):
    line = json.dumps(result, sort_keys=True)
    print(f"NAV_RESULT {line}", flush=True)
    if results_file:
        with open(results_file, "a", encoding="utf-8") as handle:
            handle.write(line + "\n")


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("names", nargs="+", help="waypoint names, e.g. kitchen desk")
    parser.add_argument("--waypoint-file", default="waypoints.yaml")
    parser.add_argument("--timeout", type=float, default=DEFAULT_TIMEOUT_S,
                        help="seconds per waypoint on the node clock (default 60)")
    parser.add_argument("--ready-timeout", type=float, default=180.0,
                        help="wall seconds to wait for sim + Nav2 (default 180)")
    parser.add_argument("--no-sim-time", action="store_true",
                        help="use the wall clock (real robot)")
    parser.add_argument("--results-file", default=None,
                        help="append one JSON line per waypoint")
    return parser.parse_args(argv)


def main(argv=None):
    args = parse_args(rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)[1:])
    _, waypoints = load_waypoint_file(resolve_waypoint_path(args.waypoint_file))
    unknown = [n for n in args.names if n not in waypoints]
    if unknown:
        print(f"unknown waypoint(s) {unknown}; known: {sorted(waypoints)}", file=sys.stderr)
        return 2

    rclpy.init(args=argv)
    node = WaypointGoalClient(use_sim_time=not args.no_sim_time)
    exit_code = 0
    try:
        if not node.wait_until_ready(args.ready_timeout):
            emit({"success": False, "reason": "sim or Nav2 not ready"}, args.results_file)
            return 1
        for name in args.names:
            outcome = node.navigate_to(waypoints[name], args.timeout)
            emit(outcome, args.results_file)
            if not outcome["success"]:
                exit_code = 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    sys.exit(main())
