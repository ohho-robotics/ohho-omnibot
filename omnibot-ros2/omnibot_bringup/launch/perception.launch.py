#!/usr/bin/env python3
"""
perception.launch.py — Run on the Pi to start all cameras + BEV stitcher.

Starts:
  1. robot_state_publisher          (URDF → /robot_description + TF)
  2. usb_cam × 5                    (front / rear / left / right / wrist)
  3. astra_camera_node (astra_pro profile) (Orbbec Astra Pro — RGB + depth via ros2_astra_camera)
  4. depthimage_to_laserscan        (depth → /scan for SLAM)
  5. bev_stitcher_node              (4 base cams → /camera/base/bev/image_raw)
  6. foxglove_bridge                (ws://localhost:<foxglove port> — this machine only)
  7. web_video_server               (http://pi-ip:<web_video_server port> — low-latency MJPEG browser viewer)
  8. rviz2                          (optional — default false; run viewer on workstation)

Run on Pi (all cameras active):
    ros2 launch omnibot_bringup perception.launch.py

Skip Astra Pro depth camera:
    ros2 launch omnibot_bringup perception.launch.py depth_camera:=false

Skip web_video_server (save a little RAM when not needed):
    ros2 launch omnibot_bringup perception.launch.py web_video:=false

Run with local RViz (Pi has a screen):
    ros2 launch omnibot_bringup perception.launch.py rviz:=true

Object perception is off by default. omnibot_perception is not in this
repository. Launch logs one warning and skips object_perception_node
until that package is installed:
    ros2 launch omnibot_bringup perception.launch.py ai_perception:=true

The Astra Pro driver (astra_camera) is not an apt package. depth_camera
defaults to true, and a missing astra_camera package is skipped with one
warning instead of failing the launch. Build ros2_astra_camera from source
when the depth camera is required.

View streams in browser (workstation):
    http://pi-ip:<web_video_server port>                                         — topic index
    http://pi-ip:<web_video_server port>/stream?topic=/camera/base/bev/image_raw — BEV (fused)
    http://pi-ip:<web_video_server port>/stream?topic=/camera/wrist/image_raw    — wrist
    http://pi-ip:<web_video_server port>/stream?topic=/camera/depth/image_raw    — depth

View outputs in RViz (workstation, over DDS):
    ros2 launch omnibot_bringup perception_viewer.launch.py

View outputs in Foxglove:
    foxglove_bridge listens on 127.0.0.1. From a workstation, either connect
    through ohho-gateway (robot.launch.py starts it), or pass
    foxglove_address:=0.0.0.0 on a network you trust. That port has no
    authentication: anyone who reaches it can drive the robot.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    LogInfo,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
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

_LOOPBACK = ("127.0.0.1", "localhost", "::1")


def _warn_if_foxglove_exposed(context):
    """Say so when foxglove listens beyond this machine."""
    enabled = LaunchConfiguration("foxglove").perform(context).strip().lower()
    address = LaunchConfiguration("foxglove_address").perform(context).strip()
    if enabled not in ("true", "1", "yes") or address in _LOOPBACK:
        return []
    return [
        LogInfo(
            msg=(
                "OHHO WARNING: foxglove_address:="
                f"{address!r} exposes foxglove ({_PORTS.FOXGLOVE}) WITHOUT "
                "authentication. Anyone on the network can drive the robot "
                "and set ROS parameters."
            )
        )
    ]


def generate_launch_description():
    pkg_desc = get_package_share_directory("omnibot_description")
    pkg_bringup = get_package_share_directory("omnibot_bringup")

    xacro_file = os.path.join(pkg_desc, "urdf", "omnibot.urdf.xacro")
    rviz_config = os.path.join(pkg_bringup, "config", "perception_full.rviz")

    robot_desc = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)

    # ── Launch arguments ──────────────────────────────────────────────────────
    declare_rviz = DeclareLaunchArgument(
        "rviz",
        default_value="false",
        description="Launch RViz2 locally (set true if Pi has a display)",
    )
    declare_foxglove = DeclareLaunchArgument(
        "foxglove",
        default_value="true",
        description=f"Foxglove WebSocket bridge (ws://localhost:{_PORTS.FOXGLOVE})",
    )
    declare_foxglove_address = DeclareLaunchArgument(
        "foxglove_address",
        default_value="127.0.0.1",
        description=(
            "Address foxglove_bridge listens on. The default is this machine "
            "only. foxglove_address:=0.0.0.0 opens it to the network with no "
            "authentication."
        ),
    )

    declare_web_video_address = DeclareLaunchArgument(
        "web_video_address",
        default_value="0.0.0.0",
        description="web_video_server listen address. 127.0.0.1 behind ohho-gateway.",
    )
    declare_robot_state_publisher = DeclareLaunchArgument(
        "robot_state_publisher",
        default_value="true",
        description="Set false when robot.launch.py already publishes the URDF",
    )
    declare_web_video = DeclareLaunchArgument(
        "web_video",
        default_value="true",
        description=f"web_video_server MJPEG streams (http://pi-ip:{_PORTS.WEB_VIDEO_SERVER})",
    )
    declare_depth_camera = DeclareLaunchArgument(
        "depth_camera",
        default_value="true",
        description="Start Orbbec Astra Pro RGB-D driver",
    )
    declare_bev = DeclareLaunchArgument(
        "bev",
        default_value="true",
        description="Start BEV stitcher (requires all 4 base cameras)",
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

    # Camera device paths — override for your hardware
    declare_cam_front = DeclareLaunchArgument(
        "cam_front",
        default_value="/dev/video2",
        description="Front base camera V4L2 device",
    )
    declare_cam_rear = DeclareLaunchArgument(
        "cam_rear",
        default_value="/dev/video10",
        description="Rear base camera V4L2 device",
    )
    declare_cam_left = DeclareLaunchArgument(
        "cam_left",
        default_value="/dev/video6",
        description="Left base camera V4L2 device",
    )
    declare_cam_right = DeclareLaunchArgument(
        "cam_right",
        default_value="/dev/video4",
        description="Right base camera V4L2 device",
    )
    declare_cam_wrist = DeclareLaunchArgument(
        "cam_wrist",
        default_value="/dev/video0",
        description="Wrist camera V4L2 device",
    )

    # ── 1. Robot State Publisher ──────────────────────────────────────────────
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_desc}],
        condition=IfCondition(LaunchConfiguration("robot_state_publisher")),
    )

    # ── 2. Base cameras (front / rear / left / right) ─────────────────────────
    # Each usb_cam node publishes:
    #   /camera/<name>/image_raw          (sensor_msgs/Image)
    #   /camera/<name>/camera_info        (sensor_msgs/CameraInfo)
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
                "camera_frame_id": "camera_front_optical_frame",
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
                "camera_frame_id": "camera_rear_optical_frame",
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
                "camera_frame_id": "camera_left_optical_frame",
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
                "camera_frame_id": "camera_right_optical_frame",
            }
        ],
    )

    # ── 3. Wrist camera ───────────────────────────────────────────────────────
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
                "camera_frame_id": "camera_wrist_optical_frame",
            }
        ],
    )

    # ── 4. Orbbec Astra Pro (RGB-D) ───────────────────────────────────────────
    # Uses ros2_astra_camera (OpenNI2 + libuvc, astra_pro profile).
    # Publishes:
    #   /camera/color/image_raw      — 640×480 RGB @ 30 Hz (UVC, 0x0501)
    #   /camera/color/camera_info
    #   /camera/depth/image_raw      — 640×480 16-bit depth in mm (OpenNI, 0x0403)
    #   /camera/depth/camera_info
    #   /camera/depth/points         — PointCloud2
    # Udev rules must be installed: see infra/udev/99-obsensor-libusb.rules
    # astra_camera is not in rosdep. Look the share directory up only when
    # the package is installed so a public checkout does not raise
    # PackageNotFoundError while building this description.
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

    # ── 5. depth → /scan (required by SLAM toolbox) ───────────────────────────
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
                "output_frame": "depth_camera_link",  # MUST be x-forward frame, not optical (z-fwd) — scan was rotated 90°
            }
        ],
        remappings=[
            ("depth", "/camera/depth/image_raw"),
            ("depth_camera_info", "/camera/depth/camera_info"),
            ("scan", "/scan"),
        ],
    )

    # ── 6. BEV stitcher ───────────────────────────────────────────────────────
    # Consumes /camera/{front,rear,left,right}/image_raw
    # Publishes /camera/base/bev/image_raw (800×800 RGB)
    bev_stitcher = Node(
        package="omnibot_lerobot",
        executable="bev_stitcher_node.py",
        name="bev_stitcher_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("bev")),
    )

    # ── 7. Foxglove bridge — browser / workstation viewer ─────────────────────
    # Open https://app.foxglove.dev → Connect → ws://localhost:<foxglove port>
    # LAN access needs foxglove_address:=0.0.0.0 (no authentication).
    # Delayed 4 s so <foxglove port> is guaranteed free after a restart.
    foxglove_bridge = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                condition=IfCondition(LaunchConfiguration("foxglove")),
                parameters=[
                    {
                        "port": _PORTS.FOXGLOVE,
                        "address": LaunchConfiguration("foxglove_address"),
                    }
                ],
            )
        ],
    )

    # ── 8. web_video_server — low-latency MJPEG browser viewer ──────────────────
    # Open http://<pi-ip>:<web_video_server port> to see a topic index, or stream directly:
    #   /stream?topic=/camera/base/bev/image_raw
    #   /stream?topic=/camera/wrist/image_raw
    #   /stream?topic=/camera/depth/image_raw
    # Near-zero CPU when no browser is connected; ~5-10% per active stream.
    web_video_server = TimerAction(
        period=4.0,
        actions=[
            Node(
                package="web_video_server",
                executable="web_video_server",
                name="web_video_server",
                output="screen",
                condition=IfCondition(LaunchConfiguration("web_video")),
                parameters=[{
                        "port": _PORTS.WEB_VIDEO_SERVER,
                        "address": LaunchConfiguration("web_video_address"),
                    }],
            )
        ],
    )

    # ── 9. RViz (optional — prefer running on workstation) ────────────────────
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
        arguments=["-d", rviz_config],
    )

    # ── AI perception — object distance + pose estimation ────────────────────
    # Publishes /perception/objects, /perception/object_info,
    # /perception/nearest_distance, /perception/query_result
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

    return LaunchDescription(
        [
            declare_rviz,
            declare_foxglove,
            declare_foxglove_address,
            OpaqueFunction(function=_warn_if_foxglove_exposed),
            declare_web_video,
            declare_web_video_address,
            declare_robot_state_publisher,
            declare_depth_camera,
            declare_bev,
            declare_ai_perception,
            declare_cam_front,
            declare_cam_rear,
            declare_cam_left,
            declare_cam_right,
            declare_cam_wrist,
            robot_state_publisher,
            cam_front,
            cam_rear,
            cam_left,
            cam_right,
            cam_wrist,
            astra_camera,
            depth_to_scan,
            bev_stitcher,
            object_perception,
            foxglove_bridge,
            web_video_server,
            rviz,
        ]
    )
