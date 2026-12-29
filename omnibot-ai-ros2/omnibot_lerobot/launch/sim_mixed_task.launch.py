# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Headless Gazebo mixed mission: navigate, VLA pick, return. Simulation only.

    ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=158 \
      ros2 launch omnibot_lerobot sim_mixed_task.launch.py \
      run_mission:=true model_type:=smolvla checkpoint:=lerobot/smolvla_base \
      device:=cuda

Starts one Gazebo apartment session (pick scene, VR cameras, gui false),
teleop_safety, cmd_vel_mux, arm_cmd_mux, policy_node, and Nav2 on the
saved map. The dispatcher is the only publisher of /policy/enable,
/arm/cmd_mode, and /control_mode, and only when run_mission is true.

Refuses to start unless ROS_LOCALHOST_ONLY=1, ROS_DOMAIN_ID is a canonical
integer from 0 to 232 other than 30, use_sim_time is true, and gui is false.
Does not start a hardware bringup. Does not set OHHO_ARM_HARDWARE.
"""

import os

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    Shutdown,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from omnibot_lerobot.scripted_vr_pick import isolation_failure
from omnibot_lerobot.sim_mission_runner import NAV_TIMEOUT_S


def _enabled(value):
    return str(value).strip().lower() in ("1", "true", "yes")


def _engines_dir():
    configured = os.environ.get("OMNIBOT_AI_ENGINES", "").strip()
    if configured and os.path.isdir(os.path.join(configured, "lerobot_engine")):
        return configured
    parent = os.path.dirname(os.path.abspath(__file__))
    for _ in range(8):
        candidate = os.path.join(parent, "omnibot-ai-engines")
        if os.path.isdir(os.path.join(candidate, "lerobot_engine")):
            return candidate
        nxt = os.path.dirname(parent)
        if nxt == parent:
            break
        parent = nxt
    return ""


def _merge_nav_params(params_file, overrides):
    import importlib.util

    from ament_index_python.packages import get_package_share_directory

    path = os.path.join(
        get_package_share_directory("omnibot_navigation"),
        "launch",
        "nav2_sim_params.py",
    )
    spec = importlib.util.spec_from_file_location("ohh588_nav2_sim_params", path)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {path}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.write_merged_params(params_file, overrides)


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    if os.environ.get("OHHO_ARM_HARDWARE"):
        raise RuntimeError(
            "Refusing to start the sim mixed task: OHHO_ARM_HARDWARE is set. "
            "This launch is simulation only."
        )
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    if not _enabled(use_sim_time):
        raise RuntimeError(
            "Refusing to start the sim mixed task unless use_sim_time is true. "
            "This launch only includes sim.launch.py."
        )
    gui = LaunchConfiguration("gui").perform(context)
    if _enabled(gui):
        raise RuntimeError(
            "Refusing to start the sim mixed task with a Gazebo GUI. Pass gui:=false."
        )

    from ament_index_python.packages import get_package_share_directory
    from nav2_common.launch import RewrittenYaml

    world = LaunchConfiguration("world").perform(context)
    model_type = LaunchConfiguration("model_type").perform(context)
    checkpoint = LaunchConfiguration("checkpoint").perform(context)
    device = LaunchConfiguration("device").perform(context)
    task = LaunchConfiguration("task").perform(context)
    seed = LaunchConfiguration("pick_place_seed").perform(context)
    nav_timeout_s = LaunchConfiguration("nav_timeout_s").perform(context)
    vla_timeout_s = LaunchConfiguration("vla_timeout_s").perform(context)
    ready_timeout_s = LaunchConfiguration("ready_timeout_s").perform(context)
    output_dir = LaunchConfiguration("output_dir").perform(context)
    run_mission = _enabled(LaunchConfiguration("run_mission").perform(context))
    openvla_4bit = _enabled(LaunchConfiguration("openvla_4bit").perform(context))
    spawn_x = LaunchConfiguration("spawn_x").perform(context)
    spawn_y = LaunchConfiguration("spawn_y").perform(context)
    spawn_yaw = LaunchConfiguration("spawn_yaw").perform(context)

    bringup = FindPackageShare("omnibot_bringup").perform(context)
    hybrid = FindPackageShare("omnibot_hybrid").perform(context)
    lerobot = FindPackageShare("omnibot_lerobot").perform(context)
    nav = get_package_share_directory("omnibot_navigation")
    sim_launch = os.path.join(bringup, "launch", "sim.launch.py")
    safety_launch = os.path.join(hybrid, "launch", "teleop_safety.launch.py")
    navigation_launch = os.path.join(nav, "launch", "autonomous_navigation.launch.py")
    policy_params = os.path.join(lerobot, "config", "policy_params.yaml")
    graph = LaunchConfiguration("graph_path").perform(context).strip() or os.path.join(
        lerobot, "config", "mixed_task_kitchen_pick.json"
    )
    params_file = os.path.join(nav, "config", "nav2_params.yaml")
    overrides = os.path.join(nav, "config", "nav2_sim_overrides.yaml")
    map_yaml = os.path.join(nav, "maps", "apartment.yaml")
    waypoint_file = os.path.join(nav, "config", "waypoints.yaml")
    merged_params = _merge_nav_params(params_file, overrides)
    sim_params = RewrittenYaml(
        source_file=merged_params,
        param_rewrites={
            "use_sim_time": "true",
            "yaml_filename": map_yaml,
            "observation_sources": "scan",
        },
        convert_types=True,
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            "world": world,
            "gui": "false",
            "drive": "planar",
            "arm": "true",
            "rosbridge": "false",
            "descriptor": "false",
            "vr": "true",
            "video": "false",
            "record_vr_session": "false",
            "pick_place": "true",
            "pick_place_seed": seed,
            "cmd_vel_from_mux": "true",
            "spawn_x": spawn_x,
            "spawn_y": spawn_y,
            "spawn_yaw": spawn_yaw,
        }.items(),
    )
    safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(safety_launch)
    )
    base_mux = Node(
        package="omnibot_hybrid",
        executable="cmd_vel_mux",
        name="cmd_vel_mux",
        output="screen",
        parameters=[{"default_mode": "teleop", "use_sim_time": False}],
    )
    arm_mux = Node(
        package="omnibot_rl",
        executable="arm_cmd_mux",
        name="arm_cmd_mux",
        output="screen",
        parameters=[{"default_mode": "teleop", "use_sim_time": False}],
    )
    policy = Node(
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
                "task_description": task,
                "publish_diagnostics": True,
                "use_sim_time": True,
                "openvla_load_in_4bit": openvla_4bit,
            },
        ],
        remappings=[("/cmd_vel", "/cmd_vel/vla")],
    )
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[sim_params],
    )
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=[
            sim_params,
            {
                "set_initial_pose": True,
                "initial_pose": {
                    "x": float(spawn_x),
                    "y": float(spawn_y),
                    "z": 0.0,
                    "yaw": float(spawn_yaw),
                },
            },
        ],
    )
    lifecycle_localization = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[
            {
                "use_sim_time": True,
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": ["map_server", "amcl"],
            }
        ],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(navigation_launch),
        launch_arguments={
            "use_sim_time": "true",
            "params_file": sim_params,
            "autostart": "true",
            "bond_timeout": "0.0",
        }.items(),
    )
    actions = [
        gazebo,
        safety,
        base_mux,
        arm_mux,
        policy,
        map_server,
        amcl,
        lifecycle_localization,
        navigation,
    ]
    if run_mission:
        driver = Node(
            package="omnibot_lerobot",
            executable="sim_mission_dispatch",
            name="sim_mission_dispatch",
            output="screen",
            parameters=[
                {
                    "sim_session": True,
                    "use_sim_time": True,
                    "output_dir": output_dir,
                    "graph_path": graph,
                    "waypoint_file": waypoint_file,
                    "world": world,
                    "model_type": model_type,
                    "checkpoint": checkpoint,
                    "device": device,
                    "nav_timeout_s": float(nav_timeout_s),
                    "vla_timeout_s": float(vla_timeout_s),
                    "ready_timeout_s": float(ready_timeout_s),
                }
            ],
        )
        actions.append(driver)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=driver,
                    on_exit=[Shutdown(reason="sim mixed task dispatcher finished")],
                )
            )
        )
    return actions


def generate_launch_description():
    failure = isolation_failure()
    if failure:
        raise RuntimeError(failure)
    if os.environ.get("OHHO_ARM_HARDWARE"):
        raise RuntimeError(
            "Refusing to start the sim mixed task: OHHO_ARM_HARDWARE is set. "
            "This launch is simulation only."
        )

    actions = []
    engines = _engines_dir()
    if engines:
        actions.append(AppendEnvironmentVariable("PYTHONPATH", engines))

    actions.extend(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Must be true. This launch only starts a Gazebo sim session.",
            ),
            DeclareLaunchArgument(
                "gui",
                default_value="false",
                description="Must stay false. The mission is headless.",
            ),
            DeclareLaunchArgument("world", default_value="apartment"),
            DeclareLaunchArgument(
                "model_type",
                default_value="smolvla",
                description="smolvla | openvla | reference_linear | reference_mlp | act | diffusion",
            ),
            DeclareLaunchArgument("checkpoint", default_value="lerobot/smolvla_base"),
            DeclareLaunchArgument("device", default_value="cuda"),
            DeclareLaunchArgument(
                "task",
                default_value="pick up the cube and place it in the bin",
            ),
            DeclareLaunchArgument("pick_place_seed", default_value="588"),
            DeclareLaunchArgument(
                "graph_path",
                default_value="",
                description="Task graph JSON. Empty uses the kitchen pick graph.",
            ),
            DeclareLaunchArgument(
                "nav_timeout_s",
                default_value=str(NAV_TIMEOUT_S),
                description="Nav2 leg budget in simulation seconds (NAV_TIMEOUT_S).",
            ),
            DeclareLaunchArgument("vla_timeout_s", default_value="45.0"),
            DeclareLaunchArgument("ready_timeout_s", default_value="240.0"),
            DeclareLaunchArgument("spawn_x", default_value="0.0"),
            DeclareLaunchArgument("spawn_y", default_value="0.0"),
            DeclareLaunchArgument("spawn_yaw", default_value="0.0"),
            DeclareLaunchArgument(
                "output_dir",
                default_value="/tmp/omnibot-sim-mission",
            ),
            DeclareLaunchArgument(
                "run_mission",
                default_value="false",
                description="Start the dispatcher. Default false leaves the policy disabled.",
            ),
            DeclareLaunchArgument(
                "openvla_4bit",
                default_value="false",
                description="Load OpenVLA in 4-bit. Ignored for other model types.",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )
    return LaunchDescription(actions)
