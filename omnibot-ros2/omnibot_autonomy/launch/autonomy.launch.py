# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Autonomy manager alone, next to a bringup that is already running.

    ros2 launch omnibot_autonomy autonomy.launch.py

Needs teleop_safety and both muxes. Nav2, MoveIt and the policy nodes are
optional: a method that is not running is left out, with the reason.
On the real robot every method is refused until it is in ``proven_methods``.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    simulation = ParameterValue(LaunchConfiguration("simulation"), value_type=bool)
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "simulation",
                default_value="false",
                description="Use /clock and allow methods without proof",
            ),
            Node(
                package="omnibot_autonomy",
                executable="autonomy_manager",
                name="autonomy_manager",
                output="screen",
                parameters=[{"simulation": simulation, "use_sim_time": simulation}],
            ),
        ]
    )
