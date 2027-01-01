# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Headless Gazebo eval for a VLA policy. Simulation only.

    ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=146 \
      ros2 launch omnibot_lerobot vla_gazebo_eval.launch.py \
      model_type:=smolvla checkpoint:=lerobot/smolvla_base device:=cuda \
      run_eval:=true

Starts sim.launch.py (apartment, pick_place, gui false, vr cameras),
teleop_safety, cmd_vel_mux, and arm_cmd_mux. policy_node stays disabled.
The eval driver is the only publisher of /policy/enable, /arm/cmd_mode,
and /control_mode, and only when run_eval is true. The default leaves
those topics alone so a launch does not start the policy.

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


def _launch_setup(context, *args, **kwargs):
    del args, kwargs
    if os.environ.get("OHHO_ARM_HARDWARE"):
        raise RuntimeError(
            "Refusing to start VLA Gazebo eval: OHHO_ARM_HARDWARE is set. "
            "This launch is simulation only."
        )
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)
    if not _enabled(use_sim_time):
        raise RuntimeError(
            "Refusing to start VLA Gazebo eval unless use_sim_time is true. "
            "This launch only includes sim.launch.py."
        )
    gui = LaunchConfiguration("gui").perform(context)
    if _enabled(gui):
        raise RuntimeError(
            "Refusing to start VLA Gazebo eval with a Gazebo GUI. Pass gui:=false."
        )

    world = LaunchConfiguration("world").perform(context)
    model_type = LaunchConfiguration("model_type").perform(context)
    checkpoint = LaunchConfiguration("checkpoint").perform(context)
    device = LaunchConfiguration("device").perform(context)
    task = LaunchConfiguration("task").perform(context)
    trials = int(LaunchConfiguration("trials").perform(context))
    seed_start = int(LaunchConfiguration("seed_start").perform(context))
    trial_timeout_s = float(LaunchConfiguration("trial_timeout_s").perform(context))
    ready_timeout_s = float(LaunchConfiguration("ready_timeout_s").perform(context))
    output_dir = LaunchConfiguration("output_dir").perform(context)
    run_eval = _enabled(LaunchConfiguration("run_eval").perform(context))
    plumbing = _enabled(LaunchConfiguration("plumbing").perform(context))
    openvla_4bit = _enabled(LaunchConfiguration("openvla_4bit").perform(context))

    rl_arm = model_type == "rl_arm"
    record_video = _enabled(LaunchConfiguration("record_video").perform(context))
    warning_model = LaunchConfiguration("warning_model").perform(context)
    record_tries = LaunchConfiguration("record_tries").perform(context)
    watch = bool(warning_model or record_tries)
    if watch and rl_arm:
        raise RuntimeError("the pick warning watches camera policies, not rl_arm")

    bringup = FindPackageShare("omnibot_bringup").perform(context)
    hybrid = FindPackageShare("omnibot_hybrid").perform(context)
    lerobot = FindPackageShare("omnibot_lerobot").perform(context)
    sim_launch = os.path.join(bringup, "launch", "sim.launch.py")
    safety_launch = os.path.join(hybrid, "launch", "teleop_safety.launch.py")
    policy_params = os.path.join(lerobot, "config", "policy_params.yaml")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            "world": world,
            "gui": "false",
            "drive": "planar",
            "arm": "true",
            "rosbridge": "false",
            "descriptor": "false",
            # The RL arm policy sees no camera, so none is rendered for it.
            "vr": "true" if record_video or not rl_arm else "false",
            "vr_camera_width": LaunchConfiguration("camera_width").perform(context),
            "vr_camera_rate": LaunchConfiguration("camera_rate").perform(context),
            "pick_place_layout": LaunchConfiguration("layout").perform(context),
            "video": "false",
            "record_vr_session": "false",
            "pick_place": "true",
            "pick_place_seed": str(seed_start),
            "cmd_vel_from_mux": "true",
            "spawn_x": "0.20",
            "spawn_y": "1.6575",
            "spawn_yaw": "-1.5707963267948966",
        }.items(),
    )
    safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(safety_launch)
    )
    # Wall-clock watchdogs. sim.launch.py is the Gazebo session and sets
    # use_sim_time on the robot side. teleop_safety pins its own clock.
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
                "serve_url": LaunchConfiguration("serve_url").perform(context),
                # From the environment, so the key stays out of the command line.
                "serve_api_key": os.environ.get("OHHO_SERVE_API_KEY", ""),
                "use_sim_time": True,
                "openvla_load_in_4bit": openvla_4bit,
            },
        ],
        remappings=[("/cmd_vel", "/cmd_vel/vla")],
    )
    actions = [gazebo, safety, base_mux, arm_mux]
    if rl_arm:
        actions += [
            Node(
                package="omnibot_lerobot",
                executable="sim_pick_poses",
                name="sim_pick_poses",
                output="screen",
                parameters=[{"use_sim_time": True, "world": world}],
            ),
            Node(
                package="omnibot_rl",
                executable="rl_arm_node",
                name="rl_arm_node",
                output="screen",
                parameters=[{"policy_path": checkpoint, "use_sim_time": True}],
                remappings=[
                    ("/rl_arm/runtime", "/policy/runtime"),
                    ("/rl_arm/inference_ms", "/policy/inference_ms"),
                ],
            ),
        ]
    else:
        actions.append(policy)
    if watch:
        actions.append(
            Node(
                package="omnibot_lerobot",
                executable="pick_warning_node",
                name="pick_warning_node",
                output="screen",
                parameters=[
                    {
                        "model_path": warning_model,
                        "record_dir": record_tries,
                        "use_sim_time": True,
                    }
                ],
            )
        )
    if run_eval:
        driver = Node(
            package="omnibot_lerobot",
            executable="vla_gazebo_eval",
            name="vla_gazebo_eval",
            output="screen",
            parameters=[
                {
                    "sim_session": True,
                    "use_sim_time": False,
                    "output_dir": output_dir,
                    "task": task,
                    "model_type": model_type,
                    "checkpoint": checkpoint,
                    "device": device,
                    "trials": trials,
                    "seed_start": seed_start,
                    "trial_timeout_s": trial_timeout_s,
                    "ready_timeout_s": ready_timeout_s,
                    "world": world,
                    "layout": LaunchConfiguration("layout").perform(context),
                    "record_video": record_video,
                    "plumbing": plumbing or model_type.startswith("reference_"),
                    "spawn_x": 0.20,
                    "spawn_y": 1.6575,
                    "spawn_z": 0.05,
                    "spawn_yaw": -1.5707963267948966,
                }
            ],
        )
        actions.append(driver)
        actions.append(
            RegisterEventHandler(
                OnProcessExit(
                    target_action=driver,
                    on_exit=[Shutdown(reason="VLA Gazebo eval driver finished")],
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
            "Refusing to start VLA Gazebo eval: OHHO_ARM_HARDWARE is set. "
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
                description="Must stay false. The eval is headless.",
            ),
            DeclareLaunchArgument("world", default_value="apartment"),
            DeclareLaunchArgument(
                "model_type",
                default_value="smolvla",
                description="smolvla | openvla | reference_linear | reference_mlp | act | diffusion | serve | rl_arm",
            ),
            DeclareLaunchArgument(
                "checkpoint",
                default_value="lerobot/smolvla_base",
            ),
            DeclareLaunchArgument("device", default_value="cuda"),
            DeclareLaunchArgument(
                "task",
                default_value="pick up the cube and place it in the bin",
            ),
            DeclareLaunchArgument("trials", default_value="10"),
            DeclareLaunchArgument(
                "layout",
                default_value="standard",
                description="low: the reachable platform the demonstrations use.",
            ),
            DeclareLaunchArgument(
                "record_video",
                default_value="false",
                description="Save an MP4 of the policy's cameras for every trial.",
            ),
            DeclareLaunchArgument(
                "warning_model",
                default_value="",
                description="Exported world model that warns of a failing pick.",
            ),
            DeclareLaunchArgument(
                "record_tries",
                default_value="",
                description="Folder for try-NNN.npz files, to train the warning.",
            ),
            DeclareLaunchArgument("camera_width", default_value="960"),
            DeclareLaunchArgument("camera_rate", default_value="30"),
            DeclareLaunchArgument(
                "serve_url",
                default_value="http://127.0.0.1:8000",
                description="ohho serve address, for model_type:=serve.",
            ),
            DeclareLaunchArgument("seed_start", default_value="446"),
            DeclareLaunchArgument("trial_timeout_s", default_value="45.0"),
            DeclareLaunchArgument("ready_timeout_s", default_value="240.0"),
            DeclareLaunchArgument(
                "output_dir",
                default_value="/tmp/omnibot-vla-gazebo-eval",
            ),
            DeclareLaunchArgument(
                "run_eval",
                default_value="false",
                description="Start the eval driver. Default false leaves the policy disabled.",
            ),
            DeclareLaunchArgument(
                "plumbing",
                default_value="false",
                description="Mark the log as a plumbing check that does not claim task success.",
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
