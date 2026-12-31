"""Mind on the robot: the only brain the other launch files start.

Starts ``world_state_node`` (fuses robot state → /agent/world_state) and
``agent_node`` (runs the AgentHarness loop). It hands every action to the
Autonomy manager, so ``omnibot_autonomy autonomy.launch.py`` must run as well.
Without it, or on a robot with no proven methods, every request is reported as
not done. See docs/mind.md.

Prereqs:
  pip install -e agent_engine            # pure-Python harness core
  pip install -e learning_engine          # optional: safety verify + reflect + learn
  export ANTHROPIC_API_KEY=sk-ant-...      # optional: cloud reasoning (else offline)

Quick-start:
  ros2 launch omnibot_orchestration agent.launch.py
  ros2 topic pub --once /agent/goal std_msgs/msg/String "data: go to the kitchen"
  ros2 topic echo /ai/status
  ros2 topic echo /agent/world_state
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = get_package_share_directory("omnibot_orchestration")
    config_file = os.path.join(pkg, "config", "agent_params.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    world_state_node = Node(
        package="omnibot_orchestration",
        executable="world_state_node",
        name="world_state_node",
        output="screen",
        parameters=[config_file, {"use_sim_time": use_sim_time}],
    )

    agent_node = Node(
        package="omnibot_orchestration",
        executable="agent_node",
        name="agent_node",
        output="screen",
        parameters=[
            config_file,
            {
                "use_sim_time": use_sim_time,
                "use_scripted_brain": ParameterValue(
                    LaunchConfiguration("use_scripted_brain"), value_type=bool
                ),
                "places_file": LaunchConfiguration("places_file"),
                "anthropic_api_key": EnvironmentVariable(
                    "ANTHROPIC_API_KEY", default_value=""
                ),
            },
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock (set true when running with Gazebo)",
            ),
            DeclareLaunchArgument(
                "use_scripted_brain",
                default_value="true",
                description=(
                    "true: a few fixed phrases, offline. false: a language "
                    "model, when ANTHROPIC_API_KEY is set"
                ),
            ),
            DeclareLaunchArgument(
                "places_file",
                default_value=[
                    FindPackageShare("omnibot_hybrid"),
                    "/config/named_locations.yaml",
                ],
                description="Named places. Mind and the manager need the same file",
            ),
            world_state_node,
            agent_node,
        ]
    )
