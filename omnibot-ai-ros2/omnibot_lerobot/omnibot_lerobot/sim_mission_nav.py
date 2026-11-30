# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""NavigateToPose client for the sim mission dispatcher.

Sends one goal at a time. Failure reasons are ``aborted``, ``timeout``, or
``rejected``. One abort that happens before the base moves is retried once,
matching ``nav_goal_policy.should_retry_abort``.
"""

from __future__ import annotations

import importlib.util
import math
import sys
import time
from pathlib import Path
from typing import Any, Callable

from omnibot_lerobot.sim_mission_runner import (
    NAV_ABORTED,
    NAV_SUCCEEDED,
    NavPose,
    Outcome,
    classify_nav,
    quaternion_from_yaw,
    should_retry_nav_abort,
)
from omnibot_lerobot.vla_gazebo_eval import repo_root

try:
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_srvs.srv import Trigger
except ImportError:
    rclpy = None
    ActionClient = GoalStatus = NavigateToPose = Trigger = None
    PoseWithCovarianceStamped = Twist = OccupancyGrid = Odometry = None
    DurabilityPolicy = HistoryPolicy = QoSProfile = ReliabilityPolicy = None

LIFECYCLE_MANAGERS = (
    "lifecycle_manager_localization/is_active",
    "lifecycle_manager_navigation/is_active",
)
_POLICY = None


def _nav_policy():
    """Load the pure Nav2 ready-check used by go_to_waypoint.py."""
    global _POLICY
    if _POLICY is not None:
        return _POLICY
    candidates: list[Path] = []
    try:
        from ament_index_python.packages import get_package_prefix

        candidates.append(
            Path(get_package_prefix("omnibot_navigation"))
            / "lib"
            / "omnibot_navigation"
            / "nav_goal_policy.py"
        )
    except Exception:
        pass
    root = repo_root()
    if root is not None:
        candidates.append(
            root / "omnibot-ros2" / "omnibot_navigation" / "scripts" / "nav_goal_policy.py"
        )
    for path in candidates:
        if not path.is_file():
            continue
        folder = str(path.parent)
        if folder not in sys.path:
            sys.path.insert(0, folder)
        spec = importlib.util.spec_from_file_location("ohh588_nav_goal_policy", path)
        if spec is None or spec.loader is None:
            continue
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        try:
            spec.loader.exec_module(module)
        except Exception:
            sys.modules.pop(spec.name, None)
            raise
        _POLICY = module
        return module
    return None


def _nav_result(reason: str, detail: str, pose: NavPose, status: int | None, moved_m: float | None) -> Outcome:
    ok = reason == "succeeded"
    message = "succeeded" if ok else (f"{reason}: {detail}" if detail else reason)
    info: dict[str, Any] = {
        "goal_x": pose.x,
        "goal_y": pose.y,
        "goal_yaw": round(pose.yaw, 6),
        "moved_m": None if moved_m is None else round(moved_m, 3),
    }
    if isinstance(status, int) and not isinstance(status, bool):
        info["nav2_status"] = status
    return Outcome(ok, reason, message, info)


class NavController:
    """One NavigateToPose client sharing the dispatcher's node."""

    def __init__(self, node: Any) -> None:
        self._node = node
        self._odom_xy: tuple[float, float] | None = None
        self._amcl = False
        self._grids = {"global": None, "local": None}
        self._distance: float | None = None
        self._client = None
        self._cmd = None
        self._lifecycle: list[Any] = []
        self._tf_buffer = None
        self._policy = _nav_policy()
        if rclpy is None or NavigateToPose is None or ActionClient is None:
            return
        if GoalStatus is not None and int(GoalStatus.STATUS_SUCCEEDED) != NAV_SUCCEEDED:
            raise RuntimeError("GoalStatus.STATUS_SUCCEEDED is not 4")
        if GoalStatus is not None and int(GoalStatus.STATUS_ABORTED) != NAV_ABORTED:
            raise RuntimeError("GoalStatus.STATUS_ABORTED is not 6")
        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._cmd = node.create_publisher(Twist, "/cmd_vel", 10)
        node.create_subscription(Odometry, "/odom", self._on_odom, 10)
        node.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl, latched
        )
        node.create_subscription(
            OccupancyGrid, "/global_costmap/costmap", self._on_global, latched
        )
        node.create_subscription(
            OccupancyGrid, "/local_costmap/costmap", self._on_local, latched
        )
        self._lifecycle = [node.create_client(Trigger, name) for name in LIFECYCLE_MANAGERS]
        try:
            from tf2_ros import Buffer, TransformListener

            self._tf_buffer = Buffer()
            self._tf_listener = TransformListener(self._tf_buffer, node)
        except ImportError:
            self._tf_buffer = None

    def _on_odom(self, msg: Any) -> None:
        position = msg.pose.pose.position
        self._odom_xy = (float(position.x), float(position.y))

    def _on_amcl(self, _msg: Any) -> None:
        self._amcl = True

    def _on_global(self, msg: Any) -> None:
        self._grids["global"] = msg

    def _on_local(self, msg: Any) -> None:
        self._grids["local"] = msg

    def _on_feedback(self, msg: Any) -> None:
        feedback = getattr(msg, "feedback", msg)
        distance = getattr(feedback, "distance_remaining", None)
        if isinstance(distance, (int, float)) and not isinstance(distance, bool):
            self._distance = float(distance)

    def zero_cmd(self) -> None:
        if self._cmd is None or Twist is None:
            return
        twist = Twist()
        end = time.monotonic() + 0.15
        while time.monotonic() < end:
            self._cmd.publish(twist)
            self._spin(0.02)

    def _spin(self, timeout: float) -> None:
        if rclpy is not None and rclpy.ok():
            rclpy.spin_once(self._node, timeout_sec=timeout)

    def _sim_seconds(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _map_tf_ready(self) -> bool:
        buffer = self._tf_buffer
        if buffer is None or rclpy is None:
            return False
        try:
            buffer.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return False
        return True

    def _grid_ready(self, which: str) -> bool:
        msg = self._grids[which]
        if msg is None:
            return False
        width = int(msg.info.width)
        height = int(msg.info.height)
        length = len(msg.data)
        policy = self._policy
        if policy is not None:
            return bool(policy.costmap_populated(width, height, length))
        return width > 0 and height > 0 and length == width * height

    def _is_active(self, client: Any) -> bool:
        if Trigger is None or not client.service_is_ready():
            return False
        future = client.call_async(Trigger.Request())
        end = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < end:
            self._spin(0.05)
        result = future.result() if future.done() else None
        return bool(result and result.success)

    def wait_until_ready(self, timeout_wall_s: float) -> bool:
        """Clock, odom, map TF, lifecycle, AMCL, both costmaps, then a short settle."""
        if self._client is None:
            return False
        policy = self._policy
        settle = 2.0 if policy is None else float(policy.SETTLE_AFTER_READY_SIM_S)
        deadline = time.monotonic() + timeout_wall_s
        ready_since = None
        while time.monotonic() < deadline:
            self._spin(0.1)
            sim = self._sim_seconds()
            if (
                sim <= 0.0
                or self._odom_xy is None
                or not self._map_tf_ready()
                or not self._client.server_is_ready()
                or not self._amcl
                or not self._grid_ready("global")
                or not self._grid_ready("local")
                or not all(self._is_active(client) for client in self._lifecycle)
            ):
                ready_since = None
                continue
            if ready_since is None:
                ready_since = sim
            if policy is not None:
                ready = policy.ready_to_send_goal(
                    sim_time_s=sim,
                    have_odom=True,
                    have_map_tf=True,
                    action_server_ready=True,
                    lifecycle_active=True,
                    have_amcl_pose=True,
                    global_costmap_populated=True,
                    local_costmap_populated=True,
                    ready_since_sim_s=ready_since,
                    settle_s=settle,
                )
            else:
                ready = (sim - ready_since) >= settle
            if ready:
                return True
        return False

    def navigate(
        self,
        pose: NavPose,
        timeout_s: float,
        ready_timeout_s: float,
        on_progress: Callable[[float], None],
    ) -> Outcome:
        if self._client is None or NavigateToPose is None:
            return _nav_result("rejected", "nav2_msgs is not installed", pose, None, None)
        if self._tf_buffer is None:
            return _nav_result("rejected", "tf2_ros is not installed", pose, None, None)
        if not self.wait_until_ready(ready_timeout_s):
            return _nav_result("timeout", "Nav2 was not ready", pose, None, None)
        outcome = self._once(pose, timeout_s, on_progress)
        detail = outcome.detail or {}
        if should_retry_nav_abort(
            status=detail.get("nav2_status"),
            moved_m=detail.get("moved_m"),
            retries_used=0,
        ):
            self.zero_cmd()
            self._node.get_logger().info("Nav2 aborted before the base moved; retrying once")
            outcome = self._once(pose, timeout_s, on_progress)
        self.zero_cmd()
        return outcome

    def _once(
        self,
        pose: NavPose,
        timeout_s: float,
        on_progress: Callable[[float], None],
    ) -> Outcome:
        self._distance = None
        start_xy = self._odom_xy
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = pose.frame_id
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.pose.position.x = pose.x
        goal.pose.pose.position.y = pose.y
        goal.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(pose.yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        send_future = self._client.send_goal_async(goal, feedback_callback=self._on_feedback)
        wall_start = time.monotonic()
        while not send_future.done() and time.monotonic() - wall_start < 15.0:
            self._spin(0.05)
        if not send_future.done():
            return _nav_result("timeout", "goal request timed out", pose, None, self._moved(start_xy))
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return _nav_result("rejected", "goal rejected by Nav2", pose, None, self._moved(start_xy))
        sim_start = self._sim_seconds()
        wall_start = time.monotonic()
        wall_limit = max(15.0 * timeout_s, timeout_s + 180.0)
        result_future = handle.get_result_async()
        initial: float | None = None
        last_progress = -1.0
        timed_out = False
        stall = False
        while not result_future.done():
            self._spin(0.05)
            if self._distance is not None:
                if initial is None:
                    initial = max(self._distance, 1e-6)
                fraction = min(1.0, max(0.0, 1.0 - (self._distance / initial)))
                if fraction - last_progress >= 0.05:
                    last_progress = fraction
                    on_progress(fraction)
            if self._sim_seconds() - sim_start > timeout_s:
                timed_out = True
                break
            if time.monotonic() - wall_start > wall_limit:
                timed_out = True
                stall = True
                break
        if timed_out:
            self._cancel(handle)
            detail = "sim clock stalled" if stall else f"not reached within {timeout_s:.0f} s"
            return _nav_result("timeout", detail, pose, None, self._moved(start_xy))
        wrapped = result_future.result()
        status = None if wrapped is None else int(wrapped.status)
        reason = classify_nav(accepted=True, timed_out=False, status=status)
        detail = "" if reason == "succeeded" else f"Nav2 status {status}"
        if reason == "succeeded":
            on_progress(1.0)
        return _nav_result(reason, detail, pose, status, self._moved(start_xy))

    def _cancel(self, handle: Any) -> None:
        cancel = handle.cancel_goal_async()
        end = time.monotonic() + 5.0
        while not cancel.done() and time.monotonic() < end:
            self._spin(0.05)

    def _moved(self, start_xy: tuple[float, float] | None) -> float | None:
        if start_xy is None or self._odom_xy is None:
            return None
        return math.hypot(self._odom_xy[0] - start_xy[0], self._odom_xy[1] - start_xy[1])
