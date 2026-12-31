# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""SO-101 arm-only simulation.

Starts the existing omnibot_arm driver with simulate:=true so the Feetech
bus stays closed, and latches the arm-only RobotDescriptor on /ohho/descriptor.

There is no mobile base in this launch: no chassis driver and no velocity
command topic. Joint commands are remapped onto the topic named by the
descriptor. Joint clamps, command timeout, and e-stop stay in the arm driver.

    ros2 launch omnibot_bringup so101_arm_sim.launch.py
    ros2 launch omnibot_bringup so101_arm_sim.launch.py rosbridge:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def _load_ohho_ports():
    """Load the vendored ohho-sdk port registry (ohho.ports/v1)."""
    import importlib.util
    from pathlib import Path

    anchor = Path(__file__).resolve()
    candidates = []
    for parent in (anchor.parent, *anchor.parents):
        candidates.append(parent / "ohho_ports.py")
        candidates.append(parent / "vendor" / "ohho_ports" / "__init__.py")
    for path in candidates:
        if not path.is_file() or path.resolve() == anchor:
            continue
        spec = importlib.util.spec_from_file_location("ohho_ports_vendor", path)
        if spec is None or spec.loader is None:
            continue
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    raise ImportError("vendored ohho_ports was not found next to this file")


_PORTS = _load_ohho_ports()


def generate_launch_description():
    arm_params = PathJoinSubstitution(
        [FindPackageShare("omnibot_arm"), "config", "arm_params.yaml"]
    )
    descriptor_yaml = PathJoinSubstitution(
        [
            FindPackageShare("omnibot_bringup"),
            "config",
            "so101_arm_only_descriptor.yaml",
        ]
    )
    use_rosbridge = LaunchConfiguration("rosbridge")
    rosbridge_address = LaunchConfiguration("rosbridge_address")

    arm_driver = Node(
        package="omnibot_arm",
        executable="arm_driver_node.py",
        name="arm_driver_node",
        output="screen",
        parameters=[arm_params, {"simulate": True}],
        remappings=[("/arm/joint_commands/out", "/arm/joint_commands")],
    )

    descriptor = Node(
        package="omnibot_bringup",
        executable="descriptor_node.py",
        name="ohho_descriptor",
        output="screen",
        parameters=[
            {
                "descriptor_yaml": descriptor_yaml,
                "kind": "sim",
            }
        ],
    )

    rosbridge = Node(
        package="rosbridge_server",
        executable="rosbridge_websocket",
        name="rosbridge_websocket",
        output="screen",
        condition=IfCondition(use_rosbridge),
        parameters=[{"port": _PORTS.ROSBRIDGE, "address": rosbridge_address}],
    )

    # Answers /rosapi/* (node and topic lists, time) for rosbridge clients.
    rosapi = Node(
        package="rosapi",
        executable="rosapi_node",
        name="rosapi",
        output="screen",
        condition=IfCondition(use_rosbridge),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "rosbridge",
                default_value="true",
                description=(
                    f"Start rosbridge_websocket on port {_PORTS.ROSBRIDGE}, bound to "
                    "rosbridge_address (127.0.0.1 by default)."
                ),
            ),
            DeclareLaunchArgument(
                "rosbridge_address",
                default_value="127.0.0.1",
                description=(
                    "Interface rosbridge_websocket binds. "
                    "127.0.0.1 is loopback only."
                ),
            ),
            arm_driver,
            descriptor,
            rosbridge,
            rosapi,
        ]
    )
