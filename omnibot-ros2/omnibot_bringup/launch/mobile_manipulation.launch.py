import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue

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
    pkg_bringup = get_package_share_directory("omnibot_bringup")
    pkg_desc = get_package_share_directory("omnibot_description")
    pkg_arm = get_package_share_directory("omnibot_arm")
    pkg_rl = get_package_share_directory("omnibot_rl")

    xacro_file = os.path.join(pkg_desc, "urdf", "omnibot.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", xacro_file]), value_type=str)
    arm_params = os.path.join(pkg_arm, "config", "arm_params.yaml")
    rl_arm_params = os.path.join(pkg_rl, "config", "rl_arm_params.yaml")

    use_rosbridge = LaunchConfiguration("use_rosbridge", default="true")
    use_foxglove = LaunchConfiguration("use_foxglove", default="true")

    # ------------------------------------------------------------------
    # 1. Yahboom base driver — remapped so cmd_vel_mux controls it.
    #    Driver reads /cmd_vel/out (mux output) instead of plain /cmd_vel.
    #    EKF owns odom→base_link TF so publish_tf is disabled here.
    # ------------------------------------------------------------------
    driver_node = Node(
        package="omnibot_driver",
        executable="yahboom_controller_node.py",
        name="yahboom_driver",
        output="screen",
        parameters=[
            {
                "serial_port": "/dev/ttyUSB0",
                "baud_rate": 115200,
                "wheel_separation_length": 0.165,
                "wheel_separation_width": 0.215,
                "wheel_radius": 0.04,
                "publish_tf": False,
                "publish_diagnostics": True,
            }
        ],
        remappings=[("/cmd_vel", "/cmd_vel/out")],
    )

    # ------------------------------------------------------------------
    # 2. teleop_safety — raw human teleop → /cmd_vel/teleop and
    #    /arm/joint_commands/teleop. Caps are not launch parameters.
    # ------------------------------------------------------------------
    teleop_safety = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("omnibot_hybrid"),
                "launch",
                "teleop_safety.launch.py",
            )
        ),
    )

    # ------------------------------------------------------------------
    # 3. cmd_vel Mux — selects among nav2 / vla / teleop / rl_nav sources.
    #    Bring-up starts in teleop. Nav2, VLA, and RL base commands are not
    #    forwarded until a human sets /control_mode. /cmd_vel/teleop is the
    #    gated output of teleop_safety.
    # ------------------------------------------------------------------
    cmd_vel_mux_node = Node(
        package="omnibot_hybrid",
        executable="cmd_vel_mux",
        name="cmd_vel_mux",
        output="screen",
        parameters=[{"default_mode": "teleop"}],
    )

    # ------------------------------------------------------------------
    # 3. Robot state publisher
    # ------------------------------------------------------------------
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    # ------------------------------------------------------------------
    # 4. EKF — fuses /odom + /imu/data → /odometry/filtered + odom→base_link TF
    # ------------------------------------------------------------------
    ekf = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, "launch", "state_estimation.launch.py")
        ),
    )

    # ------------------------------------------------------------------
    # 5. Arm driver (delayed 2 s to let base come up first).
    #    Subscribes to /arm/joint_commands/out (routed via arm_cmd_mux).
    # ------------------------------------------------------------------
    def arm_driver(context):
        overrides = {
            "publish_diagnostics": True,
            "calibration_file": LaunchConfiguration("calibration_file"),
            "robot_id": LaunchConfiguration("robot_id"),
        }
        # Set only when asked, so teleop_mode in the yaml still applies.
        if IfCondition(LaunchConfiguration("leader_follow")).evaluate(context):
            overrides["teleop_mode"] = True
        return [
            Node(
                package="omnibot_arm",
                executable="arm_driver_node.py",
                name="arm_driver_node",
                output="screen",
                parameters=[arm_params, overrides],
            )
        ]

    arm_driver_delayed = TimerAction(
        period=2.0, actions=[OpaqueFunction(function=arm_driver)]
    )

    # Leader arm → /arm/joint_commands/teleop_raw → teleop_safety →
    # arm_cmd_mux. Off by default. See docs/leader-teleop.md.
    leader_teleop_node = Node(
        package="omnibot_arm",
        executable="leader_teleop_node.py",
        name="leader_teleop_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("leader_follow")),
        parameters=[
            arm_params,
            {
                "enabled": True,
                "publish_heartbeat": ParameterValue(
                    LaunchConfiguration("leader_heartbeat"), value_type=bool
                ),
            },
        ],
    )

    # ------------------------------------------------------------------
    # 6. Arm Command Mux — /arm/joint_commands/teleop (VR / Android) forwards
    #    in teleop. /arm/joint_commands/policy (alias /arm/joint_commands) and
    #    /arm/joint_commands/rl stay held until /control_mode is vla, nav2,
    #    or rl_nav. Output is /arm/joint_commands/out → arm_driver.
    #    default_mode teleop is the startup control mode. The yaml file still
    #    names the arm source used after an autonomous switch; this dict
    #    overrides its startup mode.
    # ------------------------------------------------------------------
    arm_cmd_mux_node = Node(
        package="omnibot_rl",
        executable="arm_cmd_mux",
        name="arm_cmd_mux",
        output="screen",
        parameters=[rl_arm_params, {"default_mode": "teleop"}],
    )

    # ------------------------------------------------------------------
    # 7. Base cameras (4 × USB MJPEG)
    #    Device paths verified via v4l2-ctl --list-devices.
    # ------------------------------------------------------------------
    def _base_camera_node(name, device):
        return Node(
            package="usb_cam",
            executable="usb_cam_node_exe",
            name=f"{name}_camera",
            output="screen",
            parameters=[
                {
                    "video_device": device,
                    "image_width": 640,
                    "image_height": 480,
                    "framerate": 30.0,
                    "pixel_format": "mjpeg2rgb",
                    "camera_name": f"{name}_camera",
                    "frame_id": f"{name}_camera_optical_frame",
                }
            ],
            remappings=[
                ("image_raw", f"/camera/{name}/image_raw"),
                ("camera_info", f"/camera/{name}/camera_info"),
            ],
        )

    front_camera_node = _base_camera_node("front", "/dev/video1")
    rear_camera_node = _base_camera_node("rear", "/dev/video3")
    left_camera_node = _base_camera_node("left", "/dev/video5")
    right_camera_node = _base_camera_node("right", "/dev/video7")

    # ------------------------------------------------------------------
    # 8. Wrist camera
    # ------------------------------------------------------------------
    wrist_camera_node = Node(
        package="usb_cam",
        executable="usb_cam_node_exe",
        name="wrist_camera",
        output="screen",
        parameters=[
            {
                "video_device": "/dev/video11",
                "image_width": 640,
                "image_height": 480,
                "framerate": 30.0,
                "pixel_format": "mjpeg2rgb",
                "camera_name": "wrist_camera",
                "camera_frame_id": "wrist_camera_link",
            }
        ],
        remappings=[
            ("image_raw", "/camera/wrist/image_raw"),
            ("camera_info", "/camera/wrist/camera_info"),
        ],
    )

    # ------------------------------------------------------------------
    # 9. Orbbec Astra Pro depth camera
    # ------------------------------------------------------------------
    orbbec_camera_node = Node(
        package="orbbec_camera",
        executable="orbbec_camera_node",
        name="orbbec_astra_pro",
        output="screen",
        parameters=[
            {
                "camera_name": "depth",
                "depth_registration": True,
                "enable_point_cloud": True,
                "point_cloud_qos": "default",
                "depth_width": 640,
                "depth_height": 480,
                "depth_fps": 30,
                "color_width": 640,
                "color_height": 480,
                "color_fps": 30,
                "depth_optical_frame": "depth_camera_optical_frame",
                "color_optical_frame": "depth_camera_optical_frame",
            }
        ],
        remappings=[
            ("depth/image_raw", "/camera/depth/image_raw"),
            ("depth/camera_info", "/camera/depth/camera_info"),
            ("color/image_raw", "/camera/depth/color/image_raw"),
            ("depth/points", "/camera/depth/points"),
        ],
    )

    # ------------------------------------------------------------------
    # 10. BEV stitcher — combines 4 base cameras → /camera/base/bev/image_raw
    #     Required by policy_node and teleop_recorder_node.
    # ------------------------------------------------------------------
    bev_stitcher_node = Node(
        package="omnibot_lerobot",
        executable="bev_stitcher_node",
        name="bev_stitcher_node",
        output="screen",
        parameters=[
            {
                "canvas_size": 800,
                "output_width": 800,
                "output_height": 800,
                "src_width": 640,
                "src_height": 480,
                "publish_hz": 30.0,
            }
        ],
    )

    # ------------------------------------------------------------------
    # 11. ROSBridge + Foxglove through ohho-gateway (OHH-196).
    #     Both bind 127.0.0.1; LAN clients use wss://<pi>:<gateway port>.
    #     Opt out: gateway:=false (no authentication, prints a warning).
    # ------------------------------------------------------------------
    ohho_gateway = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_bringup, "launch", "ohho_gateway.launch.py")
        ),
        launch_arguments={
            "gateway": LaunchConfiguration("gateway"),
            "start_rosbridge": use_rosbridge,
            "start_foxglove": use_foxglove,
            "start_web_video": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_rosbridge",
                default_value="true",
                description=f"Start rosbridge on port {_PORTS.ROSBRIDGE}. LAN clients use ohho-gateway.",
            ),
            DeclareLaunchArgument(
                "use_foxglove",
                default_value="true",
                description=f"Start Foxglove bridge on port {_PORTS.FOXGLOVE}. LAN clients use ohho-gateway.",
            ),
            DeclareLaunchArgument(
                "gateway",
                default_value="true",
                description=(
                    "Publish rosbridge and foxglove through ohho-gateway (TLS + "
                    "bearer token). gateway:=false exposes them on 0.0.0.0 with "
                    "no authentication."
                ),
            ),
            DeclareLaunchArgument(
                "calibration_file",
                default_value="",
                description=(
                    "SO-101 so101_<id>.yaml. Empty uses OMNIBOT_ARM_CALIBRATION, "
                    "then robot_id. See omnibot_arm/CALIBRATION.md."
                ),
            ),
            DeclareLaunchArgument(
                "robot_id",
                default_value="",
                description=(
                    "Load so101_<robot_id>.yaml for the arm. Empty uses "
                    "OMNIBOT_ARM_ROBOT_ID."
                ),
            ),
            DeclareLaunchArgument(
                "leader_follow",
                default_value="false",
                description=(
                    "Read the leader arm and send its pose through teleop_safety."
                ),
            ),
            DeclareLaunchArgument(
                "leader_heartbeat",
                default_value="false",
                description=(
                    "Also send /ohho/heartbeat while the leader is read. This "
                    "arms base driving too. Only for sessions with no headset, "
                    "phone or browser connected."
                ),
            ),
            # Base
            driver_node,
            teleop_safety,
            cmd_vel_mux_node,
            robot_state_publisher,
            ekf,
            # Arm
            arm_driver_delayed,
            leader_teleop_node,
            arm_cmd_mux_node,
            # Cameras
            front_camera_node,
            rear_camera_node,
            left_camera_node,
            right_camera_node,
            wrist_camera_node,
            orbbec_camera_node,
            bev_stitcher_node,
            # Connectivity
            ohho_gateway,
        ]
    )
