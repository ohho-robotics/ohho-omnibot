"""Agent + hybrid stack for Nav2 goals from /agent/goal.

hybrid_robot.launch.py with Mind and the Autonomy manager switched on. A drive
also needs MoveIt, to fold the arm first. Run with sim_navigation.launch.py (or
the real robot stack) so Nav2 is up.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    hybrid_pkg = get_package_share_directory("omnibot_hybrid")

    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    hybrid = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(hybrid_pkg, "launch", "hybrid_robot.launch.py")
        ),
        launch_arguments={"use_sim_time": use_sim_time, "use_mind": "true"}.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use simulation clock",
            ),
            hybrid,
        ]
    )
