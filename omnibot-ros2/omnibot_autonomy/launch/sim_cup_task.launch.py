# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The cup task in the Gazebo apartment, with Nav2, MoveIt and the manager.

    ros2 launch omnibot_autonomy sim_cup_task.launch.py
    ros2 topic pub --once /mission/command std_msgs/msg/String \\
        "data: autonomy start cup"

The stands are 28 cm high, because the arm cannot reach the apartment's desk
or counter. The cup's position comes from Gazebo, not from a camera.
"""

import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD = "apartment"


def _include(package, name, **arguments):
    path = os.path.join(get_package_share_directory(package), "launch", name)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=arguments.items()
    )


def _spawn(name, model, x, y, z, yaw=0.0):
    models = os.path.join(get_package_share_directory("omnibot_bringup"), "models")
    where = {"-x": x, "-y": y, "-z": z, "-Y": yaw}
    return Node(
        package="ros_gz_sim",
        executable="create",
        name=f"spawn_{name}",
        output="screen",
        arguments=["-world", WORLD, "-file", os.path.join(models, model), "-name", name]
        + [str(part) for pair in where.items() for part in pair],
    )


def generate_launch_description():
    share = get_package_share_directory("omnibot_autonomy")
    with open(os.path.join(share, "config", "plans", "cup.json"), encoding="utf-8") as f:
        steps = {step["id"]: step["params"] for step in json.load(f)["subtasks"]}
    kitchen, desk = steps["pick-cup"]["surface"], steps["place-cup"]["surface"]
    cup = steps["pick-cup"]["object"]
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="false"),
            _include(
                "omnibot_navigation",
                "sim_navigation.launch.py",
                world=WORLD,
                gui=LaunchConfiguration("gui"),
                cmd_vel_from_mux="true",
            ),
            _include("omnibot_hybrid", "teleop_safety.launch.py"),
            Node(
                package="omnibot_hybrid",
                executable="cmd_vel_mux",
                name="cmd_vel_mux",
                output="screen",
                parameters=[{"default_mode": "teleop"}],
            ),
            Node(
                package="omnibot_rl",
                executable="arm_cmd_mux",
                name="arm_cmd_mux",
                output="screen",
                parameters=[{"default_mode": "teleop"}],
            ),
            _include(
                "omnibot_moveit_config",
                "move_group.launch.py",
                use_sim_time="true",
                fixed_base="false",
            ),
            _spawn("kitchen_stand", "cup_stand.sdf", kitchen["x"], kitchen["y"], 0.0),
            _spawn("desk_stand", "cup_stand.sdf", desk["x"], desk["y"], 0.0, desk["yaw"]),
            _spawn(
                "cup",
                "cup.sdf",
                cup["x"],
                cup["y"],
                kitchen["top"] + cup["height"] / 2.0 + 0.001,
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="sim_pose_bridge",
                output="screen",
                arguments=[
                    "/ohho/sim/object@nav_msgs/msg/Odometry[gz.msgs.Odometry"
                ],
            ),
            Node(
                package="omnibot_autonomy",
                executable="sim_object_pose",
                name="sim_object_pose",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
            _include("omnibot_autonomy", "autonomy.launch.py", simulation="true"),
        ]
    )
