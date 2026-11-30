# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""ROS-free checks for the scenario harness decisions in nav_goal_policy.py."""

import sys
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE / "scripts"))

from nav_goal_policy import (  # noqa: E402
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

XY_TOLERANCE_M = 0.30
YAW_TOLERANCE_RAD = 0.50
GO_TO_WAYPOINT = PACKAGE / "scripts" / "go_to_waypoint.py"


def _score(**kwargs):
    defaults = {
        "status": NAV2_STATUS_SUCCEEDED,
        "sim_elapsed_s": 16.0,
        "timeout_s": 60.0,
        "error_xy_m": 0.1,
        "error_yaw_rad": 0.1,
        "xy_tolerance_m": XY_TOLERANCE_M,
        "yaw_tolerance_rad": YAW_TOLERANCE_RAD,
    }
    defaults.update(kwargs)
    return classify_completed_goal(**defaults)


def test_scenario_limits_stay_0_30_m_and_0_50_rad():
    """The 28 Nov southwest failure was 0.302 m. That still fails. 0.300 m passes."""
    over = _score(error_xy_m=0.302, error_yaw_rad=0.22)
    assert not over.success
    assert over.reason == "final position error 0.30 m > 0.3 m"
    assert over.error_xy_m == 0.302

    on_limit = _score(error_xy_m=0.300, error_yaw_rad=0.500)
    assert on_limit.success
    assert on_limit.reason == "reached"

    yaw_over = _score(error_xy_m=0.10, error_yaw_rad=0.504)
    assert not yaw_over.success
    assert "0.50 rad > 0.5 rad" in yaw_over.reason


def test_abort_clears_time_to_goal_and_keeps_the_status():
    score = _score(status=NAV2_STATUS_ABORTED, error_xy_m=1.481, error_yaw_rad=1.571)
    assert not score.success
    assert score.reason == "Nav2 finished with status 6"
    assert score.clear_time_to_goal


def test_score_uses_the_pose_from_the_nav2_result_not_later_drift():
    goal = (-1.9, 0.7, 3.1416)
    at_result = (-1.70, 0.72, 2.98)
    # Pose from run 46150352453 southwest_to_kitchen, after the result.
    later = (-1.606, 0.772, 2.921)
    assert pose_scored_for_tolerance(at_result, later) == at_result

    xy, yaw = pose_errors(*at_result, *goal)
    later_xy, later_yaw = pose_errors(*later, *goal)
    assert _score(error_xy_m=xy, error_yaw_rad=yaw).success
    assert later_xy > XY_TOLERANCE_M
    assert not _score(error_xy_m=later_xy, error_yaw_rad=later_yaw).success


def test_retry_only_when_an_abort_happens_before_the_base_moves():
    # run 45407494786 door: status 6, final pose == start pose.
    assert motion_from_start((0.001, 0.0), (0.002, 0.0)) < 0.05
    assert should_retry_abort(status=NAV2_STATUS_ABORTED, moved_m=0.001, retries_used=0)
    # run 45822228888 kitchen: status 6 after the base had already moved ~1.5 m.
    moved = motion_from_start((0.001, 0.0), (-1.422, 0.606))
    assert moved > 1.0
    assert not should_retry_abort(status=NAV2_STATUS_ABORTED, moved_m=round(moved, 3), retries_used=0)
    assert not should_retry_abort(status=NAV2_STATUS_ABORTED, moved_m=0.001, retries_used=1)
    assert not should_retry_abort(status=NAV2_STATUS_SUCCEEDED, moved_m=0.0, retries_used=0)
    assert not should_retry_abort(status=NAV2_STATUS_ABORTED, moved_m=None, retries_used=0)
    assert not should_retry_abort(status=None, moved_m=0.0, retries_used=0)


def test_goal_waits_for_localisation_costmaps_and_a_settle():
    common = dict(
        sim_time_s=5.0,
        have_odom=True,
        have_map_tf=True,
        action_server_ready=True,
        lifecycle_active=True,
        have_amcl_pose=True,
        global_costmap_populated=True,
        local_costmap_populated=True,
        ready_since_sim_s=5.0,
    )
    assert not ready_to_send_goal(**common)
    assert ready_to_send_goal(**{**common, "sim_time_s": 5.0 + SETTLE_AFTER_READY_SIM_S})
    assert not ready_to_send_goal(**{**common, "sim_time_s": 9.0, "have_amcl_pose": False})
    assert not ready_to_send_goal(**{**common, "sim_time_s": 9.0, "global_costmap_populated": False})
    assert not ready_to_send_goal(**{**common, "sim_time_s": 9.0, "local_costmap_populated": False})
    assert not ready_to_send_goal(**{**common, "sim_time_s": 9.0, "lifecycle_active": False})
    assert not ready_to_send_goal(**{**common, "sim_time_s": 0.0, "ready_since_sim_s": -2.0})
    assert not costmap_populated(0, 0, 0)
    assert costmap_populated(60, 60, 3600)
    assert not costmap_populated(60, 60, 10)


def test_harness_calls_the_policy_and_logs_the_retry():
    source = GO_TO_WAYPOINT.read_text(encoding="utf-8")
    assert "GOAL_XY_TOLERANCE_M = 0.30" in source
    assert "GOAL_YAW_TOLERANCE_RAD = 0.50" in source
    assert "should_retry_abort" in source
    assert "pose_scored_for_tolerance" in source
    assert "ready_to_send_goal" in source
    assert "NAV_RETRY" in source
    assert "_command_zero_velocity" in source
    assert "spin_for(0.5)" not in source
