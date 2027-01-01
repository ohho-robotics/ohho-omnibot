#!/usr/bin/env python3
"""
Mission Planner — Hybrid Nav2 + VLA + RL orchestrator for OmniBot.

Parses natural mission strings and executes them in sequential phases:
  Phase 1 (nav2):    Navigate to a named location via Nav2 NavigateToPose.
  Phase 2 (vla):     Execute a semantic VLA task at the destination.
  Phase 1b (rl_nav): Navigate short-range (≤ 3 m) using RL local nav policy.
  Phase 2b (rl_arm): Execute precise arm manipulation using RL arm policy.

Mission command format  (/mission/command  std_msgs/String)
────────────────────────────────────────────────────────────
  Full hybrid (Nav2 + VLA):
    "navigate:kitchen,vla:find the red cup"
  Navigation only (Nav2):
    "navigate:bedroom"
  VLA only:
    "vla:follow the person"
  RL navigation + RL arm:
    "rl_nav:kitchen,rl_arm:pick up the cup"
  RL arm only:
    "rl_arm:pick up the cup"
  RL navigation only:
    "rl_nav:workspace"

Named locations are read from config/named_locations.yaml at startup.
rl_nav uses the same named locations as navigate.

Published topics
────────────────
  /control_mode     std_msgs/String  — "nav2" | "vla" | "teleop" | "rl_nav"
  /vla/prompt       std_msgs/String  — task description forwarded to VLA node
  /mission/status   std_msgs/String  — human-readable status string
  /rl_nav/goal      geometry_msgs/PoseStamped  — goal for RL nav node
  /arm/cmd_mode     std_msgs/String  — "policy" | "rl_arm"

Subscribed topics
─────────────────
  /mission/command  std_msgs/String  — new mission instruction
  /mission/cancel   std_msgs/String  — any message aborts current mission
  /emergency_stop   std_msgs/Bool    — true aborts the mission, cancels Nav2
                                       goals, and refuses new missions
  /ohho/safety/state std_msgs/String — reports /ohho/estop_reset, after which
                                       new missions are accepted again
  /ohho/control/state std_msgs/String — while a person holds control,
                                       /mission/command is ignored
  /ohho/control/grant std_msgs/String — missions from the person in control
  /ohho/autonomy/state std_msgs/String — while the Autonomy manager has a task,
                                       missions and cancels are left to it
"""

import json
import math
import os
import threading

import yaml
from ament_index_python.packages import get_package_share_directory

from omnibot_hybrid.control_grant import (
    TOPIC_CONTROL_GRANT,
    TOPIC_CONTROL_STATE,
    ControlLock,
    grant_json,
    parse_grant,
)
from omnibot_hybrid.stop_latch import TOPIC_SAFETY_STATE, StopLatch
from omnibot_hybrid.stream_gate import HAND_MODES

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import Bool, String
import time as _wall_time

try:
    import tf2_ros
    import tf2_geometry_msgs  # noqa: F401 — import is the availability probe

    _TF2_AVAILABLE = True
except ImportError:
    _TF2_AVAILABLE = False

# RL nav arrival detection: subscribe to /rl_nav/goal distance feedback
# via /odom. Mission planner polls for arrival using a simple timer.
_RL_NAV_ARRIVAL_POLL_HZ = 2.0  # Hz
_RL_NAV_GOAL_TOLERANCE = 0.30  # m — slightly looser than rl_nav_node's own tol
_DEFAULT_NAV2_TIMEOUT = 300.0  # s — abort if Nav2 navigation takes longer
_DEFAULT_VLA_TIMEOUT = 120.0  # s — VLA task timeout (task is fire-and-forget)
_DEFAULT_RL_ARM_TIMEOUT = 120.0  # s — RL arm task timeout


class MissionPlanner(Node):
    """
    High-level mission coordinator for hybrid Nav2 + VLA + RL control.

    State machine
    ─────────────
      idle  →  navigating  →  vla       →  done  →  idle
                    ↓               ↓
              rl_navigating  →  rl_arm  →  done  →  idle
              (cancel from any phase returns to idle)
    """

    def __init__(self):
        super().__init__("mission_planner")

        self._cb_group = ReentrantCallbackGroup()

        # Thread safety for _mission dict (accessed from multiple callbacks)
        self._mission_lock = threading.Lock()

        # TF2 buffer for frame transforms (odom → map)
        if _TF2_AVAILABLE:
            self._tf_buffer = tf2_ros.Buffer()
            self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        else:
            self._tf_buffer = None
            self._tf_listener = None

        # ── Named locations database ──────────────────────────────────────────
        self._locations: dict = {}
        self._load_locations()

        # ── State ─────────────────────────────────────────────────────────────
        # idle | navigating | vla | rl_navigating | rl_arm | done
        self._phase: str = "idle"
        self._mission: dict | None = None
        self._rl_nav_goal: PoseStamped | None = None  # for arrival polling
        self._odom_x: float = 0.0
        self._odom_y: float = 0.0
        self._phase_deadline: float = 0.0  # wall-clock deadline for current phase
        self._stop = StopLatch()
        self._control = ControlLock()
        # The Autonomy manager (omnibot_autonomy) shares /mission/command and
        # /mission/cancel. While it runs a task this node leaves the robot alone.
        self._autonomy_active = False
        # Last /control_mode/active, to see a person take over from autonomy.
        self._by_hand = True
        self._nav_goal_handle = None
        # Bumped when a Nav2 goal is sent or dropped, so a late response or
        # result from a dropped goal cannot start the next phase.
        self._nav_goal_seq: int = 0

        # ── Publishers ────────────────────────────────────────────────────────
        self._mode_pub = self.create_publisher(String, "/control_mode", 10)
        self._prompt_pub = self.create_publisher(String, "/vla/prompt", 10)
        self._status_pub = self.create_publisher(String, "/mission/status", 10)
        self._rl_goal_pub = self.create_publisher(PoseStamped, "/rl_nav/goal", 10)
        self._arm_mode_pub = self.create_publisher(String, "/arm/cmd_mode", 10)
        # The muxes ignore the two topics above while a person holds control.
        self._grant_pub = self.create_publisher(String, TOPIC_CONTROL_GRANT, 10)
        # Policy task description and enable/disable (model-agnostic topics)
        self._policy_task_pub = self.create_publisher(String, "/policy/task", 10)
        self._policy_enable_pub = self.create_publisher(Bool, "/policy/enable", 10)

        # ── Subscribers ───────────────────────────────────────────────────────
        self.create_subscription(
            String,
            "/mission/command",
            self._on_command,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            "/mission/cancel",
            self._on_cancel,
            10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Bool, "/emergency_stop", self._on_estop, 10, callback_group=self._cb_group
        )
        self.create_subscription(
            String,
            TOPIC_SAFETY_STATE,
            self._on_safety_state,
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            TOPIC_CONTROL_STATE,
            lambda msg: self._control.on_state(msg.data),
            QoSProfile(
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
            callback_group=self._cb_group,
        )
        self.create_subscription(
            String,
            TOPIC_CONTROL_GRANT,
            self._on_grant,
            10,
            callback_group=self._cb_group,
        )

        self.create_subscription(
            String,
            "/control_mode/active",
            self._on_active_mode,
            10,
            callback_group=self._cb_group,
        )

        self.create_subscription(
            String,
            "/ohho/autonomy/state",
            self._on_autonomy_state,
            QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
            callback_group=self._cb_group,
        )

        # Odometry for RL nav arrival polling
        from nav_msgs.msg import Odometry as _Odometry

        self.create_subscription(
            _Odometry, "/odom", self._odom_cb, 10, callback_group=self._cb_group
        )

        # ── Nav2 action client ────────────────────────────────────────────────
        self._nav_client = ActionClient(
            self, NavigateToPose, "navigate_to_pose", callback_group=self._cb_group
        )
        # An empty CancelGoal request cancels every goal, including one that
        # another client sent straight to Nav2.
        self._nav_cancel_client = self.create_client(
            CancelGoal,
            "navigate_to_pose/_action/cancel_goal",
            callback_group=self._cb_group,
        )

        # Publish status at 2 Hz
        self.create_timer(2.0, self._publish_status)
        # Poll RL nav arrival at _RL_NAV_ARRIVAL_POLL_HZ
        self.create_timer(1.0 / _RL_NAV_ARRIVAL_POLL_HZ, self._poll_rl_nav_arrival)
        # Check phase timeouts at 1 Hz
        self.create_timer(1.0, self._check_phase_timeout)

        self.get_logger().info(
            f"MissionPlanner ready. Known locations: {sorted(self._locations.keys())}"
        )

    # ── Location loading ──────────────────────────────────────────────────────

    def _load_locations(self) -> None:
        try:
            pkg_dir = get_package_share_directory("omnibot_hybrid")
            path = os.path.join(pkg_dir, "config", "named_locations.yaml")
            if os.path.exists(path):
                with open(path, "r") as f:
                    data = yaml.safe_load(f)
                    self._locations = data.get("locations", {})
                self.get_logger().info(
                    f"Loaded {len(self._locations)} named locations from {path}"
                )
            else:
                self.get_logger().warn(
                    f"named_locations.yaml not found at {path}. "
                    "Navigation phases will fail until the file is present."
                )
        except Exception as exc:
            self.get_logger().error(f"Failed to load named locations: {exc}")

    # ── Command parsing ───────────────────────────────────────────────────────

    def _parse_command(self, raw: str) -> dict | None:
        """
        Parse a mission string into a dict with optional keys:
          'navigate': str  — named location (Nav2)
          'vla':      str  — task description (SmolVLA)
          'rl_nav':   str  — named location (RL nav policy)
          'rl_arm':   str  — task description (RL arm policy)

        Accepted formats
        ────────────────
          "navigate:kitchen,vla:find the red cup"
          "navigate:bedroom"
          "vla:pick up the bottle"
          "go:hallway,vla:wave at the person"   (go/nav/nav2 are aliases)
          "rl_nav:kitchen,rl_arm:pick up the cup"
          "rl_arm:pick up the cup"
          "rl_nav:workspace"
        """
        NAV_KEYS = {"navigate", "nav", "nav2", "go"}
        RL_NAV_KEYS = {"rl_nav", "rl_go"}
        mission: dict = {}
        for part in raw.split(","):
            part = part.strip()
            if ":" not in part:
                continue
            key, _, val = part.partition(":")
            key = key.strip().lower()
            val = val.strip()
            if key in NAV_KEYS:
                mission["navigate"] = val
            elif key == "vla":
                mission["vla"] = val
            elif key in RL_NAV_KEYS:
                mission["rl_nav"] = val
            elif key == "rl_arm":
                mission["rl_arm"] = val
        return mission if mission else None

    # ── Subscriber callbacks ──────────────────────────────────────────────────

    def _on_autonomy_state(self, msg: String) -> None:
        try:
            state = json.loads(msg.data).get("state")
        except (ValueError, AttributeError):
            return
        active = state in ("running", "paused")
        if active and not self._autonomy_active and self._mission is not None:
            # Two planners must not drive at once. The manager sets the modes.
            self.get_logger().warn("Mission dropped: the Autonomy manager took over.")
            self._clear_mission()
            self._cancel_nav2_goal()
            self._publish_status()
        self._autonomy_active = active

    def _autonomy_has_robot(self) -> bool:
        # A manager that died cannot report the end of its task.
        return self._autonomy_active and bool(
            self.count_publishers("/ohho/autonomy/state")
        )

    def _on_grant(self, msg: String) -> None:
        mission = parse_grant(msg.data).get("mission")
        if mission is not None:
            self._accept_command(mission)

    def _on_command(self, msg: String) -> None:
        if self._control.held:
            self.get_logger().warn("Mission ignored: someone is in control.")
            return
        self._accept_command(msg.data)

    def _accept_command(self, text: str) -> None:
        if text.split(maxsplit=1)[:1] == ["autonomy"]:
            return  # For the Autonomy manager.
        if self._autonomy_has_robot():
            self.get_logger().warn("Mission refused: the Autonomy manager has a task.")
            return
        if self._stop.latched:
            self.get_logger().warn(
                "Mission refused: emergency stop is latched. "
                "Call /ohho/estop_reset, then send the mission again."
            )
            return
        if self._phase not in ("idle", "done"):
            self.get_logger().warn(
                f'Mission already running (phase="{self._phase}"). '
                "Send any message to /mission/cancel first."
            )
            return

        mission = self._parse_command(text)
        if not mission:
            self.get_logger().error(
                f'Could not parse mission: "{text}". '
                'Expected format: "navigate:<location>,vla:<task>" '
                'or "rl_nav:<location>,rl_arm:<task>" '
                'or "navigate:<location>" or "vla:<task>"'
            )
            return

        self.get_logger().info(f"New mission: {mission}")
        with self._mission_lock:
            self._mission = mission
        self._execute_mission()

    def _on_cancel(self, _msg: String) -> None:
        if self._autonomy_has_robot():
            return  # Nothing runs here. The Autonomy manager ends its own task.
        self.get_logger().info(f'Mission cancelled (was phase="{self._phase}").')
        self._clear_mission()
        self._cancel_nav2_goal()
        # A stopped robot stays in teleop until a person selects a mode.
        self._set_mode("teleop" if self._stop.latched else "nav2")
        self._set_arm_mode("policy")  # return arm control to SmolVLA
        self._publish_status()

    def _on_active_mode(self, msg: String) -> None:
        """A person who takes over ends the mission, so it cannot resume later."""
        was, self._by_hand = self._by_hand, msg.data in HAND_MODES
        # Only the change counts: the old hand mode is still reported for a
        # moment after a mission starts.
        if was or not self._by_hand or self._autonomy_has_robot():
            return
        self._cancel_nav2_goal()
        if self._nav_cancel_client.service_is_ready():
            self._nav_cancel_client.call_async(CancelGoal.Request())
        if self._mission is None:
            return
        self.get_logger().warn(f'Mission ended: a person selected "{msg.data}".')
        self._clear_mission()
        self._policy_enable_pub.publish(Bool(data=False))
        self._publish_status()

    def _on_estop(self, msg: Bool) -> None:
        if self._stop.on_emergency_stop(bool(msg.data)):
            self._abort_for_stop()

    def _on_safety_state(self, msg: String) -> None:
        if self._stop.on_safety_state(msg.data):
            self._abort_for_stop()

    def _abort_for_stop(self) -> None:
        self.get_logger().warn(
            f'Emergency stop — mission aborted (was phase="{self._phase}").'
        )
        self._clear_mission()
        self._cancel_nav2_goal()
        if self._nav_cancel_client.service_is_ready():
            self._nav_cancel_client.call_async(CancelGoal.Request())
        self._set_mode("teleop")  # also disables the policy
        self._set_arm_mode("policy")
        self._publish_status()

    def _clear_mission(self) -> None:
        self._phase = "idle"
        with self._mission_lock:
            self._mission = None
        self._rl_nav_goal = None
        self._phase_deadline = 0.0

    def _cancel_nav2_goal(self) -> None:
        """Cancel this planner's Nav2 goal and ignore anything it reports later."""
        self._nav_goal_seq += 1
        handle, self._nav_goal_handle = self._nav_goal_handle, None
        if handle is not None:
            handle.cancel_goal_async()

    def _odom_cb(self, msg) -> None:
        self._odom_x = msg.pose.pose.position.x
        self._odom_y = msg.pose.pose.position.y

    # ── Execution ─────────────────────────────────────────────────────────────

    def _execute_mission(self) -> None:
        with self._mission_lock:
            mission = self._mission
        if mission is None:
            return

        if "navigate" in mission:
            # Phase 1 (Nav2): navigate to named location
            location = mission["navigate"]
            pose = self._resolve_location(location)
            if pose is None:
                self.get_logger().error(
                    f'Unknown location "{location}". '
                    f"Known: {sorted(self._locations.keys())}"
                )
                self._phase = "idle"
                self._publish_status()
                return

            self._phase = "navigating"
            self._set_mode("nav2")
            self._phase_deadline = _wall_time.time() + _DEFAULT_NAV2_TIMEOUT
            self._publish_status()
            self.get_logger().info(
                f'[Phase 1/2] Navigating to "{location}" '
                f"({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})"
            )
            self._send_nav2_goal(pose)

        elif "rl_nav" in mission:
            # Phase 1b (RL nav): short-range RL navigation to named location
            location = mission["rl_nav"]
            pose = self._resolve_location(location)
            if pose is None:
                self.get_logger().error(
                    f'Unknown location "{location}". '
                    f"Known: {sorted(self._locations.keys())}"
                )
                self._phase = "idle"
                self._publish_status()
                return
            self._start_rl_nav_phase(pose, location)

        elif "vla" in mission:
            # VLA-only mission — skip navigation
            self._start_vla_phase()

        elif "rl_arm" in mission:
            # RL arm only — skip navigation
            self._start_rl_arm_phase()

    def _resolve_location(self, name: str) -> PoseStamped | None:
        loc = self._locations.get(name)
        if loc is None:
            return None

        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(loc["x"])
        pose.pose.position.y = float(loc["y"])
        pose.pose.position.z = 0.0

        yaw = float(loc.get("yaw", 0.0))
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    # ── Nav2 interaction ──────────────────────────────────────────────────────

    def _send_nav2_goal(self, pose: PoseStamped) -> None:
        if not self._nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                "navigate_to_pose action server not available. "
                "Is Nav2 running? Aborting mission."
            )
            self._phase = "idle"
            self._set_mode("nav2")
            self._publish_status()
            return

        goal = NavigateToPose.Goal()
        goal.pose = pose
        self._nav_goal_seq += 1
        seq = self._nav_goal_seq
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(lambda done: self._on_nav2_goal_response(done, seq))

    def _on_nav2_goal_response(self, future, seq: int) -> None:
        goal_handle = future.result()
        if seq != self._nav_goal_seq:
            # Cancelled or stopped before Nav2 answered.
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
            return
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 goal was rejected.")
            self._phase = "idle"
            self._publish_status()
            return
        self.get_logger().info("Nav2 goal accepted — navigating...")
        self._nav_goal_handle = goal_handle
        goal_handle.get_result_async().add_done_callback(
            lambda done: self._on_nav2_result(done, seq)
        )

    def _on_nav2_result(self, future, seq: int) -> None:
        if seq != self._nav_goal_seq:
            return
        self._nav_goal_handle = None
        status = future.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            # Do not start the arm phase at a place the robot did not reach.
            self.get_logger().error(
                f"Nav2 did not reach the goal (status {status}). Aborting mission."
            )
            self._clear_mission()
            self._set_mode("nav2")
            self._publish_status()
            return
        self.get_logger().info("Nav2 navigation complete.")
        with self._mission_lock:
            has_vla = self._mission and "vla" in self._mission
        if has_vla:
            self._start_vla_phase()
        else:
            self._phase = "done"
            self._set_mode("nav2")
            self._publish_status()
            self.get_logger().info("Mission complete (nav2-only).")

    # ── RL navigation phase ───────────────────────────────────────────────────

    def _start_rl_nav_phase(self, pose: PoseStamped, location: str) -> None:
        self.get_logger().info(
            f'[RL Phase 1] RL navigation to "{location}" '
            f"({pose.pose.position.x:.2f}, {pose.pose.position.y:.2f})"
        )
        self._phase = "rl_navigating"
        self._rl_nav_goal = pose
        self._set_mode("rl_nav")
        self._publish_status()
        # Publish goal to rl_nav_node
        self._rl_goal_pub.publish(pose)

    def _poll_rl_nav_arrival(self) -> None:
        """Check if robot has reached the RL nav goal (polled at 2 Hz)."""
        if self._phase != "rl_navigating" or self._rl_nav_goal is None:
            return

        gx = self._rl_nav_goal.pose.position.x
        gy = self._rl_nav_goal.pose.position.y

        rx, ry = self._odom_x, self._odom_y

        # Transform odom-frame position to map frame if TF2 is available.
        # Without TF2, we assume odom ≡ map (valid before SLAM corrections).
        if self._tf_buffer is not None:
            try:
                odom_pose = PoseStamped()
                odom_pose.header.frame_id = "odom"
                odom_pose.header.stamp = self.get_clock().now().to_msg()
                odom_pose.pose.position.x = rx
                odom_pose.pose.position.y = ry
                odom_pose.pose.orientation.w = 1.0
                map_pose = self._tf_buffer.transform(
                    odom_pose, "map", timeout=rclpy.duration.Duration(seconds=0.5)
                )
                rx = map_pose.pose.position.x
                ry = map_pose.pose.position.y
            except Exception:
                pass  # fallback to raw odom coordinates

        dist = math.sqrt((gx - rx) ** 2 + (gy - ry) ** 2)

        if dist < _RL_NAV_GOAL_TOLERANCE:
            self.get_logger().info("[RL Phase 1] RL navigation goal reached.")
            self._rl_nav_goal = None
            self._phase_deadline = 0.0
            with self._mission_lock:
                has_arm = self._mission and "rl_arm" in self._mission
            if has_arm:
                self._start_rl_arm_phase()
            else:
                self._phase = "done"
                self._set_mode("nav2")  # return base to Nav2 after RL nav
                self._publish_status()
                self.get_logger().info("Mission complete (rl_nav-only).")

    # ── Phase timeouts ────────────────────────────────────────────────────────

    def _check_phase_timeout(self) -> None:
        """Abort any phase that exceeds its deadline."""
        if self._phase in ("idle", "done"):
            return
        if self._phase_deadline == 0.0:
            return

        now = _wall_time.time()
        if now < self._phase_deadline:
            return

        self.get_logger().warn(
            f'Phase "{self._phase}" timed out after '
            f"{now - self._phase_deadline + _DEFAULT_NAV2_TIMEOUT:.0f}s. "
            "Aborting mission."
        )
        self._phase = "done"
        self._cancel_nav2_goal()
        self._set_mode("nav2")
        self._set_arm_mode("policy")
        self._phase_deadline = 0.0
        self._publish_status()

    # ── RL arm phase ──────────────────────────────────────────────────────────

    def _start_rl_arm_phase(self) -> None:
        with self._mission_lock:
            task = self._mission.get("rl_arm", "") if self._mission else ""
        self.get_logger().info(f'[RL Phase 2] RL arm task — "{task}"')
        self._phase = "rl_arm"
        self._set_arm_mode("rl_arm")
        self._phase_deadline = _wall_time.time() + _DEFAULT_RL_ARM_TIMEOUT
        self._publish_status()
        # Note: rl_arm_node reads /rl_arm/target_pose from rl_object_pose_node.
        # Mission planner does not need to supply a specific target — the pose
        # estimator continuously updates /rl_arm/target_pose.
        self.get_logger().info(
            "RL arm active. Waiting for object detection via /rl_arm/target_pose."
        )

    # ── VLA phase ─────────────────────────────────────────────────────────────

    def _start_vla_phase(self) -> None:
        with self._mission_lock:
            task = self._mission.get("vla", "") if self._mission else ""
        self._phase = "vla"
        self._set_mode("vla")
        self._set_arm_mode("policy")
        self._phase_deadline = _wall_time.time() + _DEFAULT_VLA_TIMEOUT
        self._publish_status()

        # SmolVLA: set task description then enable inference
        task_msg = String()
        task_msg.data = task
        self._policy_task_pub.publish(task_msg)

        enable_msg = Bool()
        enable_msg.data = True
        self._policy_enable_pub.publish(enable_msg)

        # OpenVLA (legacy): also publish to /vla/prompt for backward compatibility
        prompt = String()
        prompt.data = task
        self._prompt_pub.publish(prompt)

        self.get_logger().info(f'VLA task started: "{task}"')

    # ── Helpers ───────────────────────────────────────────────────────────────

    def _set_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        if self._control.held:
            self._grant_pub.publish(String(data=grant_json(both=mode)))
        else:
            self._mode_pub.publish(msg)
        # Disable SmolVLA inference whenever we leave "vla" mode
        if mode != "vla":
            disable = Bool()
            disable.data = False
            self._policy_enable_pub.publish(disable)
        self.get_logger().info(f"[MissionPlanner] Control mode → {mode}")

    def _set_arm_mode(self, mode: str) -> None:
        msg = String()
        msg.data = mode
        if self._control.held:
            self._grant_pub.publish(String(data=grant_json(arm_source=mode)))
        else:
            self._arm_mode_pub.publish(msg)
        self.get_logger().info(f"[MissionPlanner] Arm mode → {mode}")

    def _publish_status(self) -> None:
        with self._mission_lock:
            mission = self._mission
        mission_str = str(mission) if mission else "none"
        msg = String()
        msg.data = f"phase={self._phase} mission={mission_str}"
        self._status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MissionPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
