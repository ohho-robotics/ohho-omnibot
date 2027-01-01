#!/usr/bin/env python3
"""Policy inference launch for OmniBot mobile manipulation.

Starts the model-agnostic policy_node and (optionally) the arm_cmd_mux.
Swap the model by passing model_type:=act, model_type:=diffusion, etc.

Remappings applied:
  /cmd_vel → /cmd_vel/vla   (cmd_vel_mux routes this in "vla" mode)

Usage
-----
ros2 launch omnibot_lerobot policy_inference.launch.py
ros2 launch omnibot_lerobot policy_inference.launch.py model_type:=act checkpoint:=lerobot/act_base
ros2 launch omnibot_lerobot policy_inference.launch.py model_type:=smolvla checkpoint:=~/checkpoints/smolvla_run1/best
ros2 launch omnibot_lerobot policy_inference.launch.py model_type:=serve checkpoint:=checkpoints/act_vr_sim_pick/best serve_url:=http://127.0.0.1:8000
ros2 launch omnibot_lerobot policy_inference.launch.py include_arm_mux:=false
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_lerobot = get_package_share_directory("omnibot_lerobot")
    pkg_rl = get_package_share_directory("omnibot_rl")
    policy_params = os.path.join(pkg_lerobot, "config", "policy_params.yaml")
    arm_params = os.path.join(pkg_rl, "config", "rl_arm_params.yaml")

    model_type = LaunchConfiguration("model_type")
    checkpoint = LaunchConfiguration("checkpoint")
    device = LaunchConfiguration("device")
    serve_url = LaunchConfiguration("serve_url")
    include_arm_mux = LaunchConfiguration("include_arm_mux")
    warning_model = LaunchConfiguration("warning_model")

    policy_node = Node(
        package="omnibot_lerobot",
        executable="policy_node",
        name="policy_node",
        output="screen",
        parameters=[
            policy_params,
            {
                "model_type": model_type,
                "checkpoint_path": checkpoint,
                "device": device,
                "serve_url": serve_url,
            },
        ],
        remappings=[
            ("/cmd_vel", "/cmd_vel/vla"),
        ],
    )

    # Forwards /arm/joint_commands/teleop in teleop. Holds
    # /arm/joint_commands/policy until /control_mode is vla or nav2.
    arm_cmd_mux_node = Node(
        package="omnibot_rl",
        executable="arm_cmd_mux",
        name="arm_cmd_mux",
        output="screen",
        parameters=[arm_params],
        condition=IfCondition(include_arm_mux),
    )

    # Only watches and publishes /policy/warning. It moves nothing.
    pick_warning_node = Node(
        package="omnibot_lerobot",
        executable="pick_warning_node",
        name="pick_warning_node",
        output="screen",
        parameters=[{"model_path": ParameterValue(warning_model, value_type=str)}],
        condition=IfCondition(PythonExpression(["'", warning_model, "' != ''"])),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "warning_model",
                default_value="",
                description="World model (.onnx) that warns of a failing pick. Empty: off.",
            ),
            DeclareLaunchArgument(
                "model_type",
                default_value="smolvla",
                description="Policy model type: smolvla | act | diffusion | openvla | serve",
            ),
            DeclareLaunchArgument(
                "checkpoint",
                default_value="lerobot/smolvla_base",
                description="HuggingFace hub ID or local path to the model checkpoint",
            ),
            DeclareLaunchArgument(
                "device",
                default_value="cuda",
                description="Inference device: cuda | cpu",
            ),
            DeclareLaunchArgument(
                "serve_url",
                default_value="http://127.0.0.1:8000",
                description="OhhO Serve base URL used when model_type is serve",
            ),
            DeclareLaunchArgument(
                "include_arm_mux",
                default_value="true",
                description="Start arm_cmd_mux here. Set false if a parent launch already starts it.",
            ),
            policy_node,
            arm_cmd_mux_node,
            pick_warning_node,
        ]
    )
