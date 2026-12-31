#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Pure decisions for the Nav2 scenario harness. No ROS dependency.

go_to_waypoint.py applies these rules. The numbers here are the contract the
Gazebo scenarios enforce: 0.30 m / 0.50 rad, one retry, score the pose from
the moment Nav2 reports a result.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from waypoint_loader import angle_diff

# action_msgs/GoalStatus. Do not import action_msgs; this module runs in the
# ROS-free CPU CI job. go_to_waypoint.py checks the constants still match.
NAV2_STATUS_SUCCEEDED = 4
NAV2_STATUS_ABORTED = 6

# One retry, and only when the base has not actually started moving.
MAX_ABORT_RETRIES = 1
MIN_MOTION_BEFORE_RETRY_M = 0.05

# After lifecycle + localisation + costmaps are up, wait this much sim time
# before the first goal so the send does not land on the activation tick.
SETTLE_AFTER_READY_SIM_S = 2.0

AMCL_POSE_TOPIC = "/amcl_pose"
GLOBAL_COSTMAP_TOPIC = "/global_costmap/costmap"
LOCAL_COSTMAP_TOPIC = "/local_costmap/costmap"
CMD_VEL_TOPIC = "/cmd_vel"


def motion_from_start(start_xy, pose_xy) -> float | None:
    """Planar distance in metres, or None if either pose is missing."""
    if start_xy is None or pose_xy is None:
        return None
    return math.hypot(pose_xy[0] - start_xy[0], pose_xy[1] - start_xy[1])


def should_retry_abort(
    *,
    status: int | None,
    moved_m: float | None,
    retries_used: int,
    min_motion_m: float = MIN_MOTION_BEFORE_RETRY_M,
    max_retries: int = MAX_ABORT_RETRIES,
) -> bool:
    """True for a single retry of an abort that happened before the base moved.

    A status-6 result after the robot has travelled is a real navigation
    failure and is not retried. ``moved_m`` is None when /odom was missing.
    """
    if retries_used >= max_retries:
        return False
    if status != NAV2_STATUS_ABORTED:
        return False
    if moved_m is None:
        return False
    return moved_m < min_motion_m


def pose_errors(x: float, y: float, yaw: float, goal_x: float, goal_y: float, goal_yaw: float):
    """(xy metres, absolute yaw radians) of a pose against a goal."""
    xy = math.hypot(x - goal_x, y - goal_y)
    yaw_error = abs(angle_diff(yaw, goal_yaw))
    return xy, yaw_error


def pose_scored_for_tolerance(pose_at_result, pose_after_settle):
    """Score the pose captured when Nav2 reports the result.

    ``pose_after_settle`` is accepted so callers can show they are deliberately
    ignoring a later sample. The base can coast after the goal checker has
    already succeeded; that later sample is not the scenario measurement.
    """
    del pose_after_settle
    return pose_at_result


def round_error(value: float | None) -> float | None:
    if value is None:
        return None
    return round(float(value), 3)


@dataclass(frozen=True)
class NavScore:
    success: bool
    reason: str
    error_xy_m: float | None
    error_yaw_rad: float | None
    clear_time_to_goal: bool


def classify_completed_goal(
    *,
    status: int,
    sim_elapsed_s: float,
    timeout_s: float,
    error_xy_m: float | None,
    error_yaw_rad: float | None,
    xy_tolerance_m: float,
    yaw_tolerance_rad: float,
) -> NavScore:
    """Score a NavigateToPose result that already finished (not a timeout).

    Errors are rounded to 3 decimals before the comparison, which is what
    NAV_RESULT records. Tolerances are the caller's; the scenario runner
    passes 0.30 m and 0.50 rad and those limits are not loosened here.
    """
    xy = round_error(error_xy_m)
    yaw = round_error(error_yaw_rad)
    if status != NAV2_STATUS_SUCCEEDED:
        return NavScore(
            False,
            f"Nav2 finished with status {status}",
            xy,
            yaw,
            clear_time_to_goal=True,
        )
    if sim_elapsed_s > timeout_s:
        return NavScore(
            False,
            f"reached in {sim_elapsed_s:.1f} s, over {timeout_s:.0f} s",
            xy,
            yaw,
            clear_time_to_goal=False,
        )
    if xy is None or yaw is None:
        return NavScore(
            False,
            "no /odom to verify the final pose",
            xy,
            yaw,
            clear_time_to_goal=False,
        )
    if xy > xy_tolerance_m:
        return NavScore(
            False,
            f"final position error {xy:.2f} m > {xy_tolerance_m} m",
            xy,
            yaw,
            clear_time_to_goal=False,
        )
    if yaw > yaw_tolerance_rad:
        return NavScore(
            False,
            f"final yaw error {yaw:.2f} rad > {yaw_tolerance_rad} rad",
            xy,
            yaw,
            clear_time_to_goal=False,
        )
    return NavScore(True, "reached", xy, yaw, clear_time_to_goal=False)


def costmap_populated(width: int, height: int, data_length: int) -> bool:
    """True once a costmap has a full grid, not just a subscription."""
    return width > 0 and height > 0 and data_length == width * height and data_length > 0


def ready_to_send_goal(
    *,
    sim_time_s: float,
    have_odom: bool,
    have_map_tf: bool,
    action_server_ready: bool,
    lifecycle_active: bool,
    have_amcl_pose: bool,
    global_costmap_populated: bool,
    local_costmap_populated: bool,
    ready_since_sim_s: float | None,
    settle_s: float = SETTLE_AFTER_READY_SIM_S,
) -> bool:
    """True only after localisation, both costmaps, lifecycle, and a short settle."""
    inputs_ready = (
        sim_time_s > 0.0
        and have_odom
        and have_map_tf
        and action_server_ready
        and lifecycle_active
        and have_amcl_pose
        and global_costmap_populated
        and local_costmap_populated
    )
    if not inputs_ready or ready_since_sim_s is None:
        return False
    return (sim_time_s - ready_since_sim_s) >= settle_s
