#!/usr/bin/env python3
"""
omnibot_pi.launch.py — Master launch for the Raspberry Pi 5.

Run this ONCE on the Pi to bring up the complete robot stack.
Run omnibot_workstation.launch.py on the GPU PC at the same time.

What this starts (in order):
  ┌─ HARDWARE ──────────────────────────────────────────────────────────────┐
  │  robot_state_publisher   URDF → /robot_description + static TF          │
  │  yahboom_controller_node Yahboom serial → /odom, /imu/data, motors      │
  │  arm_driver_node         SO-101 6-DOF arm via Feetech bus                │
  ├─ PERCEPTION ────────────────────────────────────────────────────────────┤
  │  usb_cam × 5             front/rear/left/right/wrist cameras             │
  │  astra_camera_node       Orbbec Astra Pro — RGB + depth (OpenNI2)        │
  │  depthimage_to_laserscan depth → /scan for SLAM                          │
  │  bev_stitcher_node       4 base cams → /camera/base/bev/image_raw        │
  ├─ STATE ESTIMATION ──────────────────────────────────────────────────────┤
  │  ekf_node                EKF fuses /odom + /imu → /odometry/filtered     │
  ├─ MAPPING ───────────────────────────────────────────────────────────────┤
  │  slam_toolbox            2-D LiDAR SLAM → /map + TF (map→odom)           │
  │  rtabmap                 RGB-D SLAM → /rtabmap/cloud_map                  │
  │  octomap_server          3-D voxel map → /octomap_*                      │
  ├─ NAVIGATION ────────────────────────────────────────────────────────────┤
  │  Nav2 stack              controller, planner, behavior, bt_navigator      │
  │                          velocity_smoother, lifecycle_manager             │
  ├─ CONTROL ROUTING ───────────────────────────────────────────────────────┤
  │  teleop_safety           raw teleop → caps, watchdog, latched e-stop    │
  │  cmd_vel_mux             routes nav2/vla/teleop/rl_nav/xbox → motors      │
  │  joy_node, xbox_drive    Xbox controller, used in mode "xbox"             │
  │  arm_cmd_mux             routes teleop/policy/rl_arm → arm driver         │
  │  mission_planner         parses /mission/command → Nav2 + VLA goals       │
  ├─ OHHO VIEW ─────────────────────────────────────────────────────────────┤
  │  program_supervisor      starts and stops mapping from the tablet         │
  │  cloud_preview           small depth cloud → /ohho/view/points           │
  ├─ CONNECTIVITY ──────────────────────────────────────────────────────────┤
  │  ohho-gateway            wss://pi-ip:<gateway port> (token + TLS; default)         │
  │  foxglove / web_video / rosbridge bind 127.0.0.1 behind that gateway     │
  └─────────────────────────────────────────────────────────────────────────┘

DDS (same RMW on the Pi, the workstation, and the sim containers):
    source omnibot-ros2/omnibot_bringup/config/ros_domain.env
    rmw_cyclonedds_cpp and the static-peer profile. See docs/network.md.
    This launch sets that environment on every child process.

Usage:
    ros2 launch omnibot_bringup omnibot_pi.launch.py

Quest VR is a separate one-command profile. It does not start SLAM or Nav2,
and it does not publish rosbridge on every interface:
    ros2 launch omnibot_bringup robot_vr.launch.py

Skip depth camera (save ~70% CPU):
    ros2 launch omnibot_bringup omnibot_pi.launch.py depth_camera:=false

Skip SLAM (cameras + drive only):
    ros2 launch omnibot_bringup omnibot_pi.launch.py slam:=false

Skip Nav2 (drive + SLAM, no autonomous navigation):
    ros2 launch omnibot_bringup omnibot_pi.launch.py nav2:=false

Object perception is off by default. omnibot_perception is not in this
repository; the node is skipped with one warning naming that package:
    ros2 launch omnibot_bringup omnibot_pi.launch.py ai_perception:=false

Start it only when omnibot_perception is installed:
    ros2 launch omnibot_bringup omnibot_pi.launch.py ai_perception:=true

Headless (no foxglove/web_video):
    ros2 launch omnibot_bringup omnibot_pi.launch.py \
        foxglove:=false web_video:=false

Insecure opt-out (prints a warning; rosbridge, foxglove, and video listen
on every interface with no token):
    ros2 launch omnibot_bringup omnibot_pi.launch.py gateway:=false

Pair with workstation:
    ros2 launch omnibot_bringup omnibot_workstation.launch.py  ← GPU PC
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.descriptions import ParameterValue
from omnibot_hybrid.optional_package import PackageAvailable, optional_include_launch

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


def _cell_dds_actions():
    """Pi nodes inherit the cell RMW and cyclonedds.xml."""
    import importlib.util

    helper = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dds_env.py")
    spec = importlib.util.spec_from_file_location("omnibot_dds_env", helper)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"missing DDS helper: {helper}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.environment_actions(SetEnvironmentVariable)


def generate_launch_description():

    # ── Package directories ───────────────────────────────────────────────────
    pkg_desc = get_package_share_directory("omnibot_description")
    pkg_nav = get_package_share_directory("omnibot_navigation")
    pkg_bringup = get_package_share_directory("omnibot_bringup")

    xacro_file = os.path.join(pkg_desc, "urdf", "omnibot.urdf.xacro")
    slam_params = os.path.join(pkg_nav, "config", "slam_toolbox_params.yaml")
    rtabmap_params = os.path.join(pkg_nav, "config", "rtabmap_params.yaml")
    octomap_params = os.path.join(pkg_nav, "config", "octomap_params.yaml")
    ekf_params = os.path.join(pkg_nav, "config", "robot_localization.yaml")

    robot_desc = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    # ── Launch arguments ──────────────────────────────────────────────────────
    declare_depth_camera = DeclareLaunchArgument(
        "depth_camera",
        default_value="true",
        description="Start Orbbec Astra Pro RGB-D driver (~70% CPU)",
    )
    declare_ai_perception = DeclareLaunchArgument(
        "ai_perception",
        default_value="false",
        description=(
            "Start object_perception_node from omnibot_perception. "
            "Default false. That package is not in this repository; "
            "if it is missing, launch logs one warning and skips the node. "
            "Pass ai_perception:=true only after the package is installed."
        ),
    )
    declare_slam = DeclareLaunchArgument(
        "slam",
        default_value="true",
        description="Start 2-D mapping (slam_toolbox)",
    )
    declare_slam3d = DeclareLaunchArgument(
        "slam3d",
        default_value=LaunchConfiguration("slam"),
        description=(
            "Start 3-D mapping (rtabmap + octomap). Follows slam unless set. "
            "slam3d:=false keeps the 2-D map and frees the Pi's CPU."
        ),
    )
    declare_rtabmap_args = DeclareLaunchArgument(
        "rtabmap_args",
        default_value="--delete_db_on_start",
        description=(
            "RTAB-Map command-line arguments. The default starts a new map on "
            "every launch. Pass rtabmap_args:='' to keep the saved map."
        ),
    )
    declare_nav2 = DeclareLaunchArgument(
        "nav2",
        default_value="true",
        description="Start Nav2 autonomous navigation stack",
    )
    declare_arm = DeclareLaunchArgument(
        "arm", default_value="true", description="Start SO-101 arm driver"
    )
    declare_calibration_file = DeclareLaunchArgument(
        "calibration_file",
        default_value="",
        description=(
            "SO-101 so101_<id>.yaml. Empty uses OMNIBOT_ARM_CALIBRATION, "
            "then robot_id. See omnibot_arm/CALIBRATION.md."
        ),
    )
    declare_robot_id = DeclareLaunchArgument(
        "robot_id",
        default_value="",
        description=(
            "Load so101_<robot_id>.yaml for the arm. Empty uses "
            "OMNIBOT_ARM_ROBOT_ID."
        ),
    )
    declare_foxglove = DeclareLaunchArgument(
        "foxglove",
        default_value="true",
        description=f"foxglove on port {_PORTS.FOXGLOVE}. Loopback only when gateway:=true; LAN clients use ohho-gateway.",
    )
    declare_web_video = DeclareLaunchArgument(
        "web_video",
        default_value="true",
        description=f"web_video_server on port {_PORTS.WEB_VIDEO_SERVER}. Loopback only when gateway:=true; LAN clients use ohho-gateway.",
    )
    declare_rosbridge = DeclareLaunchArgument(
        "rosbridge",
        default_value="true",
        description=f"rosbridge on port {_PORTS.ROSBRIDGE}. Loopback only when gateway:=true; LAN clients use ohho-gateway.",
    )
    # OHH-196: authenticated gateway is the default. gateway:=false is insecure.
    declare_gateway = DeclareLaunchArgument(
        "gateway",
        default_value="true",
        description=(
            "Publish rosbridge, foxglove, and web_video_server through "
            "ohho-gateway (TLS + bearer token) and bind those servers to "
            "127.0.0.1. gateway:=false exposes them on every network interface "
            "with no authentication and prints a warning."
        ),
    )

    declare_programs = DeclareLaunchArgument(
        "programs",
        default_value="true",
        description=(
            "Let OhhO View start and stop the programs listed in "
            "config/programs.yaml (mapping, cameras)."
        ),
    )

    # Serial ports
    declare_xbox = DeclareLaunchArgument(
        "xbox",
        default_value="true",
        description="Read an Xbox controller paired with the Pi (mode xbox)",
    )
    declare_base_port = DeclareLaunchArgument(
        "base_port", default_value="/dev/ttyUSB0", description="Yahboom board"
    )
    declare_arm_port = DeclareLaunchArgument(
        "arm_port", default_value="/dev/ttyACM0", description="SO-101 arm bus"
    )

    # Camera device paths
    declare_cam_front = DeclareLaunchArgument("cam_front", default_value="/dev/video2")
    declare_cam_rear = DeclareLaunchArgument("cam_rear", default_value="/dev/video10")
    declare_cam_left = DeclareLaunchArgument("cam_left", default_value="/dev/video6")
    declare_cam_right = DeclareLaunchArgument("cam_right", default_value="/dev/video4")
    declare_cam_wrist = DeclareLaunchArgument("cam_wrist", default_value="/dev/video0")

    # ── 1. Robot State Publisher ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc}],
    )

    # ── 2. Yahboom motor driver ───────────────────────────────────────────────
    # Publishes /odom, /imu/data, /joint_states; subscribes /cmd_vel/out
    yahboom_controller = Node(
        package="omnibot_driver",
        executable="yahboom_controller_node.py",
        name="yahboom_controller_node",
        output="screen",
        parameters=[
            {
                "serial_port": LaunchConfiguration("base_port"),
                "baud_rate": 115200,
                "wheel_radius": 0.04,
                "wheel_separation_width": 0.215,
                "wheel_separation_length": 0.165,
                # EKF owns odom->base_link TF (double-broadcast causes jitter)
                "publish_tf": False,
                # Android app subscribes /diagnostics — publish driver health
                "publish_diagnostics": True,
                # The controller goes through cmd_vel_mux (xbox_drive below).
                "joy_drives": False,
            }
        ],
        remappings=[("cmd_vel", "/cmd_vel/out")],
    )

    # AI perception is optional and off by default. omnibot_perception is
    # not in this repository.
    object_perception = Node(
        package="omnibot_perception",
        executable="object_perception_node",
        name="object_perception_node",
        output="screen",
        condition=PackageAvailable(
            "omnibot_perception",
            LaunchConfiguration("ai_perception"),
        ),
    )

    # -- Remote rosbag recorder (Android app record button) -----------------
    rosbag_recorder = Node(
        package="omnibot_hybrid",
        executable="rosbag_recorder",
        name="rosbag_recorder",
        output="screen",
    )

    # ── 3. SO-101 Arm driver ──────────────────────────────────────────────────
    arm_driver = Node(
        package="omnibot_arm",
        executable="arm_driver_node.py",
        name="arm_driver_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("arm")),
        parameters=[
            {
                "follower_port": LaunchConfiguration("arm_port"),
                "baudrate": 1000000,
                "publish_rate": 100.0,
                "calibration_file": LaunchConfiguration("calibration_file"),
                "robot_id": LaunchConfiguration("robot_id"),
            }
        ],
        remappings=[("joint_commands", "/arm/joint_commands/out")],
    )

    # ── 4. Cameras ────────────────────────────────────────────────────────────
    _cam_params = {
        "framerate": 30.0,
        "image_width": 640,
        "image_height": 480,
        "pixel_format": "mjpeg2rgb",
        "io_method": "mmap",
    }
    cam_front = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam_front",
        namespace="camera/front",
        output="screen",
        parameters=[
            {
                **_cam_params,
                "video_device": LaunchConfiguration("cam_front"),
                "camera_name": "front",
                "frame_id": "front_camera_optical_frame",
            }
        ],
    )
    cam_rear = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam_rear",
        namespace="camera/rear",
        output="screen",
        parameters=[
            {
                **_cam_params,
                "video_device": LaunchConfiguration("cam_rear"),
                "camera_name": "rear",
                "frame_id": "rear_camera_optical_frame",
            }
        ],
    )
    cam_left = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam_left",
        namespace="camera/left",
        output="screen",
        parameters=[
            {
                **_cam_params,
                "video_device": LaunchConfiguration("cam_left"),
                "camera_name": "left",
                "frame_id": "left_camera_optical_frame",
            }
        ],
    )
    cam_right = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam_right",
        namespace="camera/right",
        output="screen",
        parameters=[
            {
                **_cam_params,
                "video_device": LaunchConfiguration("cam_right"),
                "camera_name": "right",
                "frame_id": "right_camera_optical_frame",
            }
        ],
    )
    cam_wrist = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="usb_cam_wrist",
        namespace="camera/wrist",
        output="screen",
        parameters=[
            {
                **_cam_params,
                "video_device": LaunchConfiguration("cam_wrist"),
                "camera_name": "wrist",
                "frame_id": "camera_wrist_optical_frame",
            }
        ],
    )

    # ── 5. Orbbec Astra Pro RGB-D ─────────────────────────────────────────────
    # astra_camera is not in rosdep. Resolve its launch file only when the
    # package is installed so the default launch does not raise
    # PackageNotFoundError.
    astra_camera = optional_include_launch(
        package="astra_camera",
        relative_path=("launch", "astra_pro.launch.xml"),
        when=LaunchConfiguration("depth_camera"),
        warn_when_disabled=False,
        launch_arguments={
            "camera_name": "camera",
            "depth_registration": "true",
            "enable_point_cloud": "true",
            "enable_colored_point_cloud": "false",
            "color_depth_synchronization": "false",
            "oni_log_level": "none",
        },
    )

    # The Astra driver publishes its own TF tree rooted at camera_link. Join it
    # to the URDF mount so RTAB-Map can place the colour and depth images.
    astra_mount_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="astra_mount_tf",
        condition=IfCondition(LaunchConfiguration("depth_camera")),
        arguments=[
            "--frame-id",
            "depth_camera_link",
            "--child-frame-id",
            "camera_link",
        ],
    )

    # ── 6. depth → /scan ─────────────────────────────────────────────────────
    depth_to_scan = Node(
        package="depthimage_to_laserscan",
        executable="depthimage_to_laserscan_node",
        name="depthimage_to_laserscan",
        output="screen",
        condition=IfCondition(LaunchConfiguration("depth_camera")),
        parameters=[
            {
                "scan_height": 1,
                "range_min": 0.3,
                "range_max": 8.0,
                # A LaserScan frame needs x forward and z up. The optical
                # frame has z forward, which stands the scan on end.
                "output_frame": "depth_camera_link",
            }
        ],
        remappings=[
            ("depth", "/camera/depth/image_raw"),
            ("depth_camera_info", "/camera/depth/camera_info"),
            ("scan", "/scan"),
        ],
    )

    # ── 7. BEV stitcher ───────────────────────────────────────────────────────
    bev_stitcher = Node(
        package="omnibot_lerobot",
        executable="bev_stitcher_node",
        name="bev_stitcher_node",
        output="screen",
    )

    # ── 8. EKF state estimation ───────────────────────────────────────────────
    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_params],
        remappings=[("odometry/filtered", "/odometry/filtered")],
    )

    # ── 9. SLAM toolbox (2-D) ─────────────────────────────────────────────────
    # A lifecycle node on Jazzy: without autostart it never publishes /map.
    # Do not include slam_toolbox.launch.py here. Its params_file argument
    # would leak into the Nav2 launch below and replace nav2_params.yaml.
    slam_toolbox = LifecycleNode(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        namespace="",
        autostart=True,
        output="screen",
        condition=IfCondition(LaunchConfiguration("slam")),
        parameters=[slam_params, {"use_sim_time": False}],
    )

    # ── 10. RTAB-Map (3-D RGB-D SLAM) ────────────────────────────────────────
    rtabmap = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        condition=IfCondition(LaunchConfiguration("slam3d")),
        parameters=[rtabmap_params, {"use_sim_time": False}],
        remappings=[
            ("rgb/image", "/camera/color/image_raw"),
            ("rgb/camera_info", "/camera/color/camera_info"),
            ("depth/image", "/camera/depth/image_raw"),
            ("depth/camera_info", "/camera/depth/camera_info"),
            ("odom", "/odometry/filtered"),
            ("grid_map", "/rtabmap/grid_map"),
        ],
        arguments=[LaunchConfiguration("rtabmap_args")],
    )

    # ── 11. OctoMap server ────────────────────────────────────────────────────
    octomap_server = Node(
        package="octomap_server",
        executable="octomap_server_node",
        name="octomap_server",
        output="screen",
        condition=IfCondition(LaunchConfiguration("slam3d")),
        parameters=[octomap_params, {"use_sim_time": False}],
        remappings=[("cloud_in", "/rtabmap/cloud_map")],
    )

    # ── 12. Nav2 stack ────────────────────────────────────────────────────────
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav, "launch", "autonomous_navigation.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("nav2")),
    )

    # ── 13. teleop_safety ─────────────────────────────────────────────────────
    # /cmd_vel/teleop_raw and /arm/joint_commands/teleop_raw → gated
    # /cmd_vel/teleop and /arm/joint_commands/teleop. Caps are not parameters.
    teleop_safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("omnibot_hybrid"),
                "launch",
                "teleop_safety.launch.py",
            )
        ),
    )

    # ── 14. cmd_vel mux ───────────────────────────────────────────────────────
    # Routes: nav2 | vla | teleop | rl_nav → /cmd_vel/out → yahboom_controller
    cmd_vel_mux = Node(
        package="omnibot_hybrid",
        executable="cmd_vel_mux",
        name="cmd_vel_mux",
        output="screen",
        parameters=[{"default_mode": "nav2"}],
    )

    # The controller drives only while the mode is "xbox", so this can stay on.
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("xbox")),
        parameters=[{"deadzone": 0.1, "autorepeat_rate": 20.0}],
    )
    xbox_drive = Node(
        package="omnibot_driver",
        executable="xbox_drive.py",
        name="xbox_drive",
        output="screen",
        condition=IfCondition(LaunchConfiguration("xbox")),
    )

    # ── 15. arm_cmd_mux ───────────────────────────────────────────────────────
    # Routes: teleop | policy | rl_arm → /arm/joint_commands/out → arm_driver
    arm_cmd_mux = Node(
        package="omnibot_rl",
        executable="arm_cmd_mux",
        name="arm_cmd_mux",
        output="screen",
        condition=IfCondition(LaunchConfiguration("arm")),
    )

    # ── 16. Mission planner ───────────────────────────────────────────────────
    # Parses /mission/command → Nav2 + VLA + RL goals
    mission_planner = Node(
        package="omnibot_hybrid",
        executable="mission_planner",
        name="mission_planner",
        output="screen",
    )

    # ── 17. OhhO View ─────────────────────────────────────────────────────────
    # Start and stop mapping from the tablet, and a small 3-D cloud to look at.
    # Mapping started here (slam:=true) shows there as "already on".
    program_supervisor = Node(
        package="omnibot_bringup",
        executable="program_supervisor.py",
        name="ohho_program_supervisor",
        output="screen",
        condition=IfCondition(LaunchConfiguration("programs")),
        parameters=[
            {
                "programs_yaml": os.path.join(pkg_bringup, "config", "programs.yaml"),
                "sim": False,
            }
        ],
    )
    cloud_preview = Node(
        package="omnibot_bringup",
        executable="cloud_preview.py",
        name="ohho_cloud_preview",
        output="screen",
        condition=IfCondition(LaunchConfiguration("depth_camera")),
    )

    # ── OHH-196 ohho-gateway (default). Opt out: gateway:=false (insecure). ──
    # Delayed like the previous connectivity nodes so DDS can settle first.
    # The snippet binds rosbridge, foxglove, and web_video_server to 127.0.0.1
    # unless gateway is turned off. teleop_safety (above) still gates raw teleop.
    ohho_gateway = TimerAction(
        period=4.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_bringup, "launch", "ohho_gateway.launch.py")
                ),
                launch_arguments={
                    "gateway": LaunchConfiguration("gateway"),
                    "start_rosbridge": LaunchConfiguration("rosbridge"),
                    "start_foxglove": LaunchConfiguration("foxglove"),
                    "start_web_video": LaunchConfiguration("web_video"),
                }.items(),
            )
        ],
    )

    # ── Assemble ──────────────────────────────────────────────────────────────
    return LaunchDescription(
        [
            *_cell_dds_actions(),
            # Arguments
            declare_depth_camera,
            declare_ai_perception,
            declare_slam,
            declare_slam3d,
            declare_rtabmap_args,
            declare_nav2,
            declare_arm,
            declare_calibration_file,
            declare_robot_id,
            declare_foxglove,
            declare_web_video,
            declare_rosbridge,
            declare_gateway,
            declare_programs,
            declare_xbox,
            declare_base_port,
            declare_arm_port,
            declare_cam_front,
            declare_cam_rear,
            declare_cam_left,
            declare_cam_right,
            declare_cam_wrist,
            # Hardware
            robot_state_publisher,
            yahboom_controller,
            arm_driver,
            # Perception
            cam_front,
            cam_rear,
            cam_left,
            cam_right,
            cam_wrist,
            astra_camera,
            astra_mount_tf,
            depth_to_scan,
            bev_stitcher,
            # State estimation
            ekf,
            object_perception,
            rosbag_recorder,
            # Mapping
            slam_toolbox,
            rtabmap,
            octomap_server,
            # Navigation
            nav2,
            # Control routing
            teleop_safety,
            cmd_vel_mux,
            joy_node,
            xbox_drive,
            arm_cmd_mux,
            mission_planner,
            # OhhO View
            program_supervisor,
            cloud_preview,
            # Connectivity (delayed to let DDS settle). OHH-196 gateway.
            ohho_gateway,
        ]
    )
