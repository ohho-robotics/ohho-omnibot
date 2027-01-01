"""The robot as the Autonomy manager sees it, over ROS 2.

``AutonomyManager`` decides what happens. This module does it: it switches the
base and arm modes, runs each method, and checks the result by measuring.

Each attempt is a generator that the manager steps at every tick. It yields
while it waits, and it returns an ``Outcome``. Closing it, which is what
``cancel`` does, runs its ``finally`` blocks, so a goal is always cancelled.
"""

import json
import math
import re
import traceback
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from statistics import median
from xml.etree import ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import ParallelGripperCommand
from geometry_msgs.msg import Pose, PoseStamped, Twist
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    CollisionObject,
    Constraints,
    JointConstraint,
    MoveItErrorCodes,
)
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState, LaserScan
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, Float64, String
from tf2_ros import Buffer, TransformException, TransformListener

from omnibot_autonomy import checks, line_up
from omnibot_autonomy.arm_reach import ARM_JOINTS, ArmReach, OutOfReach
from omnibot_autonomy.attempt import Attempt, Failed
from omnibot_autonomy.manager import Outcome
from omnibot_autonomy.methods import METHODS, Facts, listing
from omnibot_autonomy.plan import ARM, BASE
from omnibot_hybrid.control_grant import (
    TOPIC_CONTROL_GRANT,
    TOPIC_CONTROL_STATE,
    ControlLock,
    grant_json,
)

LATCHED = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
GRIPPER = "arm_gripper"
GRIPPER_OPEN_RAD = 0.8
GRIPPER_CLOSED_RAD = -0.1
FRESH_S = 1.0
RUNTIME_FRESH_S = 5.0
WARNING_FRESH_S = 3.0
MODE_RESEND_S = 0.5
MODE_LIMIT_S = 8.0
# How far a pose may be off and still count as reached or kept.
POSE_REACHED_RAD = 0.10
POSE_KEPT_RAD = 0.15
ARRIVED_M = 0.35
APPROACH_M = 0.10
RELEASE_M = 0.004
IN_HAND_M = 0.06
NAV_START_S = 60.0
CREEP_LIMIT_S = 60.0
BLOCKED_LIMIT_S = 5.0
SILENT_POLICY_S = 5.0
SPEED = 0.3
SPEED_HOLDING = 0.2


def _yaw(rotation):
    return math.atan2(
        2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1.0 - 2.0 * (rotation.y**2 + rotation.z**2),
    )


def _pose(x, y, z, yaw):
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
    pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return pose


def read_named_poses(srdf_text):
    """Named arm poses from the MoveIt configuration."""
    return {
        state.get("name"): {j.get("name"): float(j.get("value")) for j in state}
        for state in ET.fromstring(srdf_text).findall("group_state")
        if state.get("group") == "arm"
    }


class Robot:
    def __init__(self, node, named_poses, simulation, proven):
        self._node = node
        self._poses = named_poses
        self._simulation = simulation
        self._proven = frozenset(proven)
        self.control = ControlLock()
        self.surfaces = []
        self._standing = None  # an object this robot put down
        self._reach = None
        self._pool = ThreadPoolExecutor(max_workers=1)

        self._wanted = {}
        self._sent_at = {}
        self._agreed = {BASE: False, ARM: False}
        self._active = {}
        self._joints = {}
        self._activity = ({}, -math.inf)
        self._object = (None, -math.inf)
        self._scan = (None, -math.inf)
        self._runtime = ({}, -math.inf)
        self._warning = ({}, -math.inf)
        self._moves_at = {"policy": -math.inf, "rl_arm": -math.inf}
        self._latency = deque(maxlen=10)
        self._planner_phase = "idle"
        self._stopped = False
        # An emergency stop cuts the arm's motor power. Only /arm/enable brings
        # it back (docs/safety.md), and that stays a person's decision.
        self._arm_power = True
        self.base_limit = ""

        self._mode_pubs = {
            BASE: node.create_publisher(String, "/base/control_mode", 10),
            ARM: node.create_publisher(String, "/arm/control_mode", 10),
        }
        self._grants = node.create_publisher(String, TOPIC_CONTROL_GRANT, 10)
        self._cmd_vel = node.create_publisher(Twist, "/cmd_vel", 10)
        self._task = node.create_publisher(String, "/policy/task", 10)
        self._enable = node.create_publisher(Bool, "/policy/enable", 10)
        self._rl_goal = node.create_publisher(PoseStamped, "/rl_nav/goal", 10)

        def text(topic, use, qos=10):
            node.create_subscription(String, topic, lambda msg: use(msg.data), qos)

        text(TOPIC_CONTROL_STATE, self.control.on_state, LATCHED)
        text("/control_mode/active", lambda mode: self._active.update({BASE: mode}))
        text("/arm/control_mode/active", lambda mode: self._active.update({ARM: mode}))
        text("/base/limit/active", lambda limit: setattr(self, "base_limit", limit))
        text("/arm/activity", self._on_activity)
        text("/policy/runtime", self._on_runtime, LATCHED)
        text("/policy/warning", self._on_warning, LATCHED)
        text("/mission/status", self._on_planner)
        text("/robot_description", self._on_description, LATCHED)
        node.create_subscription(Bool, "/emergency_stop", self._on_stop, 10)
        node.create_subscription(Bool, "/arm/enable", self._on_enable, 10)
        node.create_subscription(JointState, "/arm/joint_states", self._on_joints, 10)
        node.create_subscription(
            PoseStamped, "/rl_arm/target_pose", self._on_object, 10
        )
        node.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        node.create_subscription(
            Float64,
            "/policy/inference_ms",
            lambda msg: self._latency.append(msg.data),
            10,
        )
        for key, topic in (
            ("policy", "/arm/joint_commands/policy"),
            ("rl_arm", "/arm/joint_commands/rl"),
        ):
            node.create_subscription(
                JointState,
                topic,
                lambda _msg, key=key: self._moves_at.update({key: self.now()}),
                10,
            )
        self._nav = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self._moveit = ActionClient(node, MoveGroup, "move_action")
        self._gripper = ActionClient(
            node, ParallelGripperCommand, "/moveit_gripper/gripper_cmd"
        )
        self._tf = Buffer()
        self._tf_listener = TransformListener(self._tf, node)

    # ── Inputs ────────────────────────────────────────────────────────────────

    def now(self):
        return self._node.get_clock().now().nanoseconds * 1e-9

    def _on_description(self, text):
        if self._reach is None:
            self._reach = ArmReach(text)

    def _on_stop(self, msg):
        self._stopped = bool(msg.data)
        if self._stopped:
            self._arm_power = False

    def _on_enable(self, msg):
        # The arm driver ignores this while the stop is pressed.
        self._arm_power = bool(msg.data) and not self._stopped

    def _on_joints(self, msg):
        for name, position in zip(msg.name, msg.position):
            key = name if name.startswith("arm_") else f"arm_{name}"
            self._joints[key] = float(position)

    def _on_activity(self, text):
        try:
            self._activity = (json.loads(text), self.now())
        except ValueError:
            pass

    def _on_runtime(self, text):
        try:
            self._runtime = (json.loads(text), self.now())
        except ValueError:
            pass

    def _on_warning(self, text):
        try:
            self._warning = (json.loads(text), self.now())
        except ValueError:
            pass

    def _on_planner(self, text):
        found = re.match(r"phase=(\w+)", text)
        if found:
            self._planner_phase = found.group(1)

    def _on_object(self, msg):
        if msg.header.frame_id == "base_link":
            point = msg.pose.position
            self._object = ((point.x, point.y, point.z), self.now())

    def _on_scan(self, msg):
        self._scan = (msg, self.now())

    def _fresh(self, stamped, limit=FRESH_S):
        value, at = stamped
        return value if self.now() - at < limit else None

    def _transform(self, parent, child):
        try:
            return self._tf.lookup_transform(parent, child, rclpy.time.Time()).transform
        except TransformException:
            return None

    def here(self):
        """Where the robot is on the map: x, y, yaw. None when it is lost."""
        found = self._transform("map", "base_link")
        if found is None:
            return None
        return found.translation.x, found.translation.y, _yaw(found.rotation)

    def _here(self):
        here = self.here()
        if here is None:
            raise Failed("the robot does not know where it is on the map")
        return here

    def _base_height(self):
        found = self._transform("base_footprint", "base_link")
        if found is None:
            raise Failed("the robot model is not being published")
        return found.translation.z

    # ── What the manager asks for ─────────────────────────────────────────────

    def busy_elsewhere(self):
        """The older mission planner is moving the robot."""
        return self._planner_phase not in ("idle", "done")

    def not_ready(self):
        """Why nothing may start. Empty when the robot can work."""
        if not self._arm_power:
            return "the arm motors are off. Switch them on first"
        return ""

    def in_carry(self):
        report = self._fresh(self._activity)
        return bool(report and report.get("carry"))

    def hold(self, part):
        self._send_mode(part, "hold")

    def hand_over(self, part):
        # Someone who picked the Xbox controller keeps it.
        xbox = part == BASE and self._active.get(BASE) == "xbox"
        self._send_mode(part, "xbox" if xbox else "teleop")

    def start(self, step, method):
        run = {
            "nav2": self._go,
            "rl_nav": self._go,
            "moveit": self._with_moveit,
            "policy": self._with_policy,
            "rl_arm": self._with_policy,
        }[method.key]
        def log_error():
            self._node.get_logger().error(
                f"{method.name}, step {step.id}: {traceback.format_exc()}"
            )

        return Attempt(run(step, method), log_error)

    def _policy_runtime(self):
        """What policy_node says about its model. None unless one is loaded."""
        runtime = self._fresh(self._runtime, RUNTIME_FRESH_S)
        if runtime is None or runtime.get("loaded") is not True:
            return None
        return runtime

    def facts(self, step=None):
        """Measurements for choosing a method. Without a step, no distance."""
        missing = {}
        if not self._nav.server_is_ready():
            missing["nav2"] = "Nav2 is not running"
        if self._node.count_publishers("/cmd_vel/rl") == 0:
            missing["rl_nav"] = "RL navigation is not running"
        if not (self._moveit.server_is_ready() and self._gripper.server_is_ready()):
            missing["moveit"] = "MoveIt is not running"
        elif self._reach is None:
            missing["moveit"] = "no robot model"
        if self._policy_runtime() is None:
            missing["policy"] = "no policy is loaded"
        if self._node.count_publishers("/arm/joint_commands/rl") == 0:
            missing["rl_arm"] = "the RL arm policy is not running"
        elif self._fresh(self._object) is None:
            missing["rl_arm"] = "nothing tracks the object"
        elif self._node.count_publishers("/rl_arm/place_pose") == 0:
            missing["rl_arm"] = "nothing says where to put the object"
        distance = None
        here = self.here()
        if step is not None and step.goal is not None and here is not None:
            distance = math.hypot(step.goal.x - here[0], step.goal.y - here[1])
        return Facts(
            simulation=self._simulation,
            ready=frozenset(m.key for m in METHODS if m.key not in missing),
            missing=missing,
            proof=self._proven,
            latency_ms={"policy": median(self._latency)} if self._latency else {},
            distance_m=distance,
        )

    def report(self):
        """Measurements for ``/ohho/autonomy/state``."""
        gripper = self._joints.get(GRIPPER)
        runtime = self._policy_runtime()
        model = None
        if runtime is not None:
            model = {
                "type": str(runtime.get("model_type") or "unknown"),
                "checkpoint": str(runtime.get("checkpoint") or ""),
            }
        return {
            "methods": listing(self.facts(), model and model["type"]),
            "model": model,
            "pick_warning": checks.pick_warning(self._fresh(self._warning, WARNING_FRESH_S)),
            "simulation": self._simulation,
            "modes": dict(self._active),
            "arm_power": self._arm_power,
            "base_limit": self.base_limit,
            "policy_ms": round(median(self._latency), 1) if self._latency else None,
            "gripper": None if gripper is None else round(gripper, 3),
            "object_tracked": self._fresh(self._object) is not None,
        }

    # ── Modes ─────────────────────────────────────────────────────────────────

    def _send_mode(self, part, mode):
        if self._wanted.get(part) != mode:
            self._agreed[part] = False
        self._wanted[part] = mode
        self._sent_at[part] = self.now()
        if self.control.held:
            self._grants.publish(String(data=grant_json(**{part: mode})))
        else:
            self._mode_pubs[part].publish(String(data=mode))

    def watch_modes(self):
        """Repeat a mode that did not arrive. Return the parts someone else changed."""
        changed = {}
        for part, wanted in self._wanted.items():
            active = self._active.get(part)
            if active == wanted:
                self._agreed[part] = True
            elif self.now() - self._sent_at[part] < MODE_RESEND_S:
                continue
            elif self._agreed[part]:
                changed[part] = active
            else:
                self._send_mode(part, wanted)
        return changed

    def _mode(self, part, mode):
        self._send_mode(part, mode)
        deadline = self.now() + MODE_LIMIT_S
        while self._active.get(part) != mode:
            if self.now() > deadline:
                raise Failed(f"the {part} did not switch to {mode}")
            yield

    # ── Waiting ───────────────────────────────────────────────────────────────

    def _sleep(self, seconds):
        until = self.now() + seconds
        while self.now() < until:
            yield

    def _result(self, future, seconds, label):
        deadline = self.now() + seconds
        while not future.done():
            if self.now() > deadline:
                raise Failed(label)
            yield
        return future.result()

    def _run_goal(self, client, goal, seconds, name):
        """Send a goal and wait for its result. None when it was refused."""
        sent = client.send_goal_async(goal)
        try:
            handle = yield from self._result(sent, 15.0, f"{name} did not answer")
        except BaseException:
            # It may still be accepted after we stopped waiting.
            sent.add_done_callback(
                lambda done: done.result().accepted and done.result().cancel_goal_async()
            )
            raise
        if not handle.accepted:
            return None
        finished = handle.get_result_async()
        try:
            return (yield from self._result(finished, seconds, f"{name} took too long"))
        finally:
            if not finished.done():
                handle.cancel_goal_async()

    # ── Base ──────────────────────────────────────────────────────────────────

    def _go(self, step, method):
        params = step.params
        back_off = float(params.get("back_off", 0.0))
        if back_off:
            here = self._here()
            spot = line_up.to_map(here, -back_off, 0.0)
            yield from self._creep(lambda: spot, here[2])
        if method.key == "nav2":
            yield from self._mode(BASE, "nav2")
            yield from self._navigate(step.goal)
        else:
            yield from self._mode(BASE, "rl_nav")
            yield from self._rl_navigate(step.goal)
        here = self._here()
        away = math.hypot(step.goal.x - here[0], step.goal.y - here[1])
        if away > ARRIVED_M:
            raise Failed(f"it stopped {away:.2f} m from the goal")
        if "line_up" not in params:
            return Outcome(True, f"Arrived, {away * 100:.0f} cm from the point")
        # Nav2 keeps sending zeros for a moment after it arrives.
        yield from self._sleep(1.5)
        target, yaw = params["line_up"], step.goal.yaw

        def spot():
            x, y = target["x"], target["y"]
            seen = self._fresh(self._object) if target.get("track") else None
            if seen is not None:
                x, y = line_up.to_map(self._here(), seen[0], seen[1])
            ahead = target["ahead"]
            return x - ahead * math.cos(yaw), y - ahead * math.sin(yaw)

        off = yield from self._creep(spot, yaw)
        return Outcome(True, f"In place, {off * 100:.1f} cm off")

    def _navigate(self, place):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = place.frame_id
        goal.pose.pose = _pose(place.x, place.y, 0.0, place.yaw)
        ready_by = self.now() + NAV_START_S
        aborted = False
        while True:
            done = yield from self._run_goal(self._nav, goal, 600.0, "Nav2")
            if done is None:
                # It refuses goals until its own start-up has finished.
                if self.now() > ready_by:
                    raise Failed("Nav2 refused the goal")
            elif done.status == GoalStatus.STATUS_SUCCEEDED:
                return
            elif aborted:
                raise Failed("Nav2 gave up twice")
            else:
                aborted = True
            yield from self._sleep(2.0)

    def _rl_navigate(self, place):
        goal = PoseStamped()
        goal.header.frame_id = place.frame_id
        goal.pose = _pose(place.x, place.y, 0.0, place.yaw)
        self._rl_goal.publish(goal)
        while True:
            here = self._here()
            if math.hypot(place.x - here[0], place.y - here[1]) < ARRIVED_M:
                return
            yield

    def _obstacles(self):
        """Lidar points, and the surfaces in the plan, as the base sees them.

        The lidar looks over anything lower than itself, such as a low table.
        """
        scan = self._fresh(self._scan)
        if scan is None:
            raise Failed("no lidar")
        frame = self._transform("base_link", scan.header.frame_id)
        if frame is None:
            raise Failed("the lidar's place on the robot is not known")
        mount = (frame.translation.x, frame.translation.y, _yaw(frame.rotation))
        here = self._here()
        known = [
            line_up.to_robot(here, *point)
            for surface in self.surfaces
            for point in line_up.outline(surface)
        ]
        return known + [
            line_up.to_map(mount, r * math.cos(angle), r * math.sin(angle))
            for r, angle in (
                (r, scan.angle_min + i * scan.angle_increment)
                for i, r in enumerate(scan.ranges)
            )
            if math.isfinite(r) and scan.range_min < r < 1.0
        ]

    def _creep(self, spot, yaw):
        """Drive slowly and straight to a map point. Return how far off it ended."""
        yield from self._mode(BASE, "nav2")
        settled = line_up.Settled()
        deadline = self.now() + CREEP_LIMIT_S
        blocked_since = None
        try:
            while True:
                here = self._here()
                dx, dy = line_up.to_robot(here, *spot())
                turn = line_up.wrap(yaw - here[2])
                if settled.update(dx, dy, turn, self.now()):
                    return math.hypot(dx, dy)
                if self.now() > deadline:
                    raise Failed(f"it could not line up, {math.hypot(dx, dy):.2f} m off")
                vx, vy, wz = line_up.twist(dx, dy, turn)
                hit = line_up.in_the_way(self._obstacles(), vx, vy)
                if hit is not None:
                    vx = vy = wz = 0.0
                    if blocked_since is None:
                        blocked_since = self.now()
                    elif self.now() - blocked_since > BLOCKED_LIMIT_S:
                        raise Failed(
                            f"something is in the way, {line_up.side(*hit)}"
                        )
                else:
                    blocked_since = None
                move = Twist()
                move.linear.x, move.linear.y, move.angular.z = vx, vy, wz
                self._cmd_vel.publish(move)
                yield
        finally:
            self._cmd_vel.publish(Twist())

    # ── Arm, with MoveIt ──────────────────────────────────────────────────────

    def _with_moveit(self, step, _method):
        yield from self._mode(ARM, "moveit")
        run = {
            "pose": self._take_pose,
            "keep": self._keep_pose,
            "pick": self._pick,
            "place": self._place,
        }[step.action]
        return (yield from run(step))

    def _named(self, step):
        pose = self._poses.get(step.params["pose"])
        if pose is None:
            raise Failed(f'there is no arm pose "{step.params["pose"]}"')
        return pose

    def _off_by(self, pose):
        try:
            return max(abs(self._joints[name] - value) for name, value in pose.items())
        except KeyError as exc:
            raise Failed("the arm does not report its joints") from exc

    def _take_pose(self, step):
        pose = self._named(step)
        yield from self._move_arm(pose, SPEED)
        return Outcome(True, f"In the {step.params['pose']} pose")

    def _keep_pose(self, step):
        """Runs until the steps it lasts for are done, or something slips."""
        pose, with_object = self._named(step), bool(step.params.get("holding"))
        yield from self._move_arm(pose, SPEED_HOLDING if with_object else SPEED)
        gone_since = None
        while True:
            if self._off_by(pose) > POSE_KEPT_RAD:
                raise Failed("the arm left its pose")
            slipped = self._slipped() if with_object else ""
            if slipped:
                if gone_since is None:
                    gone_since = self.now()
                elif self.now() - gone_since > 0.5:
                    return Outcome(
                        False, f"the gripper lost what it held: {slipped}", fatal=True
                    )
            else:
                gone_since = None
            yield

    def _slipped(self):
        """How it is known that the object is gone. Empty while it is held."""
        if not checks.holding(self._joints[GRIPPER]):
            return f"the fingers are at {self._joints[GRIPPER]:.2f} rad"
        seen = self._fresh(self._object)
        if seen is None:
            return ""
        hand = self._reach.grasp_point([self._joints[name] for name in ARM_JOINTS])
        away = math.dist(seen, hand)
        return f"it is {away * 100:.0f} cm away" if away >= IN_HAND_M else ""

    def _solve(self, x, y, z):
        """Arm joints at a point and above it, from high to low."""
        near = [self._joints[name] for name in ARM_JOINTS]

        def work():
            solved, last = [], near
            for up in (APPROACH_M, APPROACH_M / 2, 0.0):
                joints = self._reach.level_grasp((x, y, z + up), last)
                solved.append(joints)
                last = list(joints.values())
            return solved

        try:
            return (
                yield from self._result(
                    self._pool.submit(work), 60.0, "the arm pose took too long to find"
                )
            )
        except OutOfReach as exc:
            raise Failed(str(exc)) from exc

    def _pick(self, step):
        thing, surface = step.params["object"], step.params["surface"]
        here, floor = self._here(), self._base_height()
        x, y = line_up.to_robot(here, thing["x"], thing["y"])
        z = surface["top"] + thing["height"] / 2.0 - floor
        seen = self._fresh(self._object)
        if seen is not None:
            x, y, z = seen
        above, middle, low = yield from self._solve(x, y, z)
        yield from self._grip(GRIPPER_OPEN_RAD)
        standing = {
            "x": thing["x"], "y": thing["y"], "top": surface["top"],
            "width": thing["width"], "height": thing["height"],
        }
        yield from self._move_arm(above, SPEED, standing)
        yield from self._move_arm(middle, SPEED)
        yield from self._move_arm(low, SPEED_HOLDING)
        yield from self._grip(GRIPPER_CLOSED_RAD)
        yield from self._sleep(0.5)
        if not checks.holding(self._joints[GRIPPER]):
            yield from self._move_arm(above, SPEED)
            raise Failed(checks.EMPTY_TEXT)
        self._standing = None
        yield from self._move_arm(middle, SPEED_HOLDING)
        yield from self._move_arm(above, SPEED_HOLDING)
        yield from self._sleep(0.5)
        if self._slipped():
            raise Failed("it slipped out of the fingers")
        lifted = self._lifted(step)
        if lifted is False:
            raise Failed("the object is still on the surface")
        return Outcome(True, checks.HELD_TEXT + (" and it was lifted" if lifted else ""))

    def _lifted(self, step):
        seen = self._fresh(self._object)
        if seen is None:
            return None
        return checks.lifted(
            seen[2] + self._base_height(),
            step.params["surface"]["top"],
            step.params["object"]["height"],
        )

    def _place(self, step):
        thing, surface = step.params["object"], step.params["surface"]
        if not checks.holding(self._joints[GRIPPER]):
            return Outcome(False, "there is nothing in the gripper", fatal=True)
        x, y = line_up.to_robot(self._here(), thing["x"], thing["y"])
        z = surface["top"] + thing["height"] / 2.0 + RELEASE_M - self._base_height()
        above, middle, low = yield from self._solve(x, y, z)
        yield from self._move_arm(above, SPEED_HOLDING)
        yield from self._move_arm(middle, SPEED_HOLDING)
        yield from self._move_arm(low, SPEED_HOLDING)
        yield from self._grip(GRIPPER_OPEN_RAD)
        yield from self._sleep(0.5)
        yield from self._move_arm(middle, SPEED_HOLDING)
        yield from self._move_arm(above, SPEED)
        self._standing = {
            "x": thing["x"], "y": thing["y"], "top": surface["top"],
            "width": thing["width"], "height": thing["height"],
        }
        return self._placed(step)

    def _placed(self, step):
        """Where the object ended up. Unknown when nothing tracks it."""
        seen = self._fresh(self._object)
        if seen is None:
            return Outcome(None, "The fingers opened, but nothing can see the object")
        thing, surface = step.params["object"], step.params["surface"]
        x, y = line_up.to_map(self._here(), seen[0], seen[1])
        return checks.placed(
            (x, y, seen[2] + self._base_height()),
            (thing["x"], thing["y"]),
            surface["top"],
            thing["height"],
        )

    def _grip(self, position):
        goal = ParallelGripperCommand.Goal()
        goal.command.name = [GRIPPER]
        goal.command.position = [position]
        done = yield from self._run_goal(self._gripper, goal, 20.0, "the gripper")
        if done is None or done.status != GoalStatus.STATUS_SUCCEEDED:
            raise Failed("the gripper did not move")
        # Closing may stop early, on an object. Opening may not.
        if position > checks.OPEN_ABOVE_RAD > self._joints[GRIPPER]:
            raise Failed("the gripper did not open")

    def _move_arm(self, joints, speed, standing=None):
        """Plan around the furniture and move. Tries three times."""
        for pause in (0.0, 1.0, 1.0):
            yield from self._sleep(pause)
            goal = self._arm_goal(joints, speed, standing or self._standing)
            done = yield from self._run_goal(self._moveit, goal, 120.0, "MoveIt")
            code = None if done is None else done.result.error_code.val
            if code == MoveItErrorCodes.SUCCESS:
                if self._off_by(joints) <= POSE_REACHED_RAD:
                    return
        raise Failed(f"MoveIt could not move the arm there (code {code})")

    def _arm_goal(self, joints, speed, standing):
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "arm"
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnect"
        request.num_planning_attempts = 3
        request.allowed_planning_time = 5.0
        request.max_velocity_scaling_factor = speed
        request.max_acceleration_scaling_factor = speed
        request.start_state.is_diff = True
        request.goal_constraints.append(
            Constraints(
                joint_constraints=[
                    JointConstraint(
                        joint_name=name,
                        position=value,
                        tolerance_above=0.005,
                        tolerance_below=0.005,
                        weight=1.0,
                    )
                    for name, value in joints.items()
                ]
            )
        )
        scene = goal.planning_options.planning_scene_diff
        scene.is_diff = True
        scene.robot_state.is_diff = True
        here = self.here()
        if here is not None:
            scene.world.collision_objects = self._furniture(here, standing)
        return goal

    def _furniture(self, here, standing):
        floor = self._base_height()
        found = []

        def add(name, kind, sizes, x, y, z, yaw):
            shape = CollisionObject(id=name, operation=CollisionObject.ADD)
            shape.header.frame_id = "base_link"
            shape.primitives = [SolidPrimitive(type=kind, dimensions=sizes)]
            shape.primitive_poses = [
                _pose(*line_up.to_robot(here, x, y), z - floor, yaw - here[2])
            ]
            found.append(shape)

        for index, s in enumerate(self.surfaces):
            # A hair lower than it is, so standing on it is not a collision.
            top = s["top"] - 0.005
            add(
                f"surface_{index}", SolidPrimitive.BOX,
                [float(s["size_x"]), float(s["size_y"]), top],
                s["x"], s["y"], top / 2.0, s["yaw"],
            )
        if standing is not None:
            height = float(standing["height"])
            add(
                "standing", SolidPrimitive.CYLINDER,
                [height, standing["width"] / 2.0],
                standing["x"], standing["y"], standing["top"] + height / 2.0, 0.0,
            )
        return found

    # ── Arm, with a policy ────────────────────────────────────────────────────

    def _with_policy(self, step, method):
        """The policy decides how to move. The measurements decide if it worked."""
        yield from self._mode(ARM, method.mode)
        learned = method.key == "policy"
        if learned:
            self._task.publish(String(data=str(step.params.get("task", step.title))))
            self._enable.publish(Bool(data=True))
        started, check = self.now(), checks.PickCheck()
        limit = (step.timeout_s or method.timeout_s) - 1.0
        try:
            while True:
                yield
                quiet = self.now() - max(started, self._moves_at[method.key])
                if quiet > SILENT_POLICY_S:
                    raise Failed(f"it sent no moves for {SILENT_POLICY_S:.0f} s")
                gripper = self._joints[GRIPPER]
                if step.action == "pick":
                    outcome = check.update(gripper, self._lifted(step), self.now())
                    if outcome is not None:
                        return outcome
                elif step.action == "place" and gripper > checks.OPEN_ABOVE_RAD:
                    yield from self._sleep(1.0)
                    return self._placed(step)
                elif step.action == "task" and self.now() - started > limit:
                    return Outcome(None, f"The policy ran for {limit:.0f} s")
        finally:
            if learned:
                self._enable.publish(Bool(data=False))
