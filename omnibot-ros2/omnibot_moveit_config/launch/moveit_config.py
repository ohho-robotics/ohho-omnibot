# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Build MoveItConfigs for the mecanum_bot SRDF.

The installed MoveItConfigsBuilder reads ``.setup_assistant`` from the
package share directory. String mappings replace the xacro args in that
file (an empty dict would fall back to them).
"""

from __future__ import annotations

# Sends trajectories to moveit_arm_gate, so they pass through arm_cmd_mux and
# obey the arm mode, the emergency stop and the arm driver's limits.
GATED_CONTROLLERS = "config/moveit_controllers_gated.yaml"
# Sends trajectories straight to the ros2_control controllers. Only for the
# demo, which has no muxes and no real arm.
DIRECT_CONTROLLERS = "config/moveit_controllers.yaml"


def build_moveit_config(mappings: dict[str, str], controllers: str):
    if not mappings:
        raise ValueError(
            "xacro mappings must be set; an empty dict falls back to .setup_assistant"
        )
    from moveit_configs_utils import MoveItConfigsBuilder

    return (
        MoveItConfigsBuilder("mecanum_bot", package_name="omnibot_moveit_config")
        .robot_description(mappings=mappings)
        .robot_description_semantic()
        .robot_description_kinematics()
        .joint_limits()
        .planning_pipelines(
            default_planning_pipeline="ompl",
            pipelines=["ompl", "pilz_industrial_motion_planner"],
            load_all=False,
        )
        .trajectory_execution(file_path=controllers, moveit_manage_controllers=False)
        .planning_scene_monitor(
            # Only robot_state_publisher may publish /robot_description. The
            # controller manager takes the first one it sees, and this one
            # names the robot's own hardware driver, also in simulation.
            publish_robot_description=False,
            publish_robot_description_semantic=True,
        )
        .pilz_cartesian_limits()
        .to_moveit_configs()
    )
