#!/usr/bin/env python3
"""Run MoveIt trajectories through the arm mux.

MoveIt normally sends a trajectory straight to the arm controller. That skips
``arm_cmd_mux``, so the arm mode, the emergency stop and the arm driver's
per-command limit would not apply to it. This node offers MoveIt the same two
actions and streams them as ordinary joint commands instead.

  Actions:
    /moveit_arm/follow_joint_trajectory   control_msgs/FollowJointTrajectory
    /moveit_gripper/gripper_cmd           control_msgs/ParallelGripperCommand

  Output:
    /arm/joint_commands/moveit   → arm_cmd_mux, which forwards it only while the
                                   arm mode is "moveit"

  Inputs:
    /arm/control_mode/active     ← a goal is refused, or a running one aborted,
                                   when the arm mode is not "moveit"
    /arm/joint_states            ← measured joints
    /arm/joint_commands/out      ← what the gripper was last told, by any method,
                                   so a new goal does not loosen its grip
    /emergency_stop, /ohho/safety/state ← a stop aborts the running goal

When a goal ends for any reason this node goes silent, and the arm driver holds
the last target. Trajectory time follows the ROS clock, so it matches a
simulator that runs slower than real time.
"""

import threading
import time

from omnibot_rl.arm_stream_gate import (
    ARM_CONTROL_MODES,
    MOVEIT_SOURCE,
    TOPIC_JOINT_COMMANDS_MOVEIT,
)
from omnibot_rl.stop_latch import TOPIC_SAFETY_STATE, StopLatch
from omnibot_rl.trajectory_player import TrajectoryError, TrajectoryPlayer, keep_grip

import rclpy
from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

GRIPPER = "arm_gripper"
ARM_JOINTS = (
    "arm_shoulder_pan",
    "arm_shoulder_lift",
    "arm_elbow_flex",
    "arm_wrist_flex",
    "arm_wrist_roll",
)
ALL_JOINTS = (*ARM_JOINTS, GRIPPER)
STREAM_PERIOD_S = 0.02
JOINT_STATE_TIMEOUT_S = 0.5
# MoveIt itself allows 0.05 rad. This is the backstop.
START_TOLERANCE_RAD = 0.15
# Same as arm_sim_logic.HOLD_TOLERANCE_RAD: the arm sags a little under load.
GOAL_TOLERANCE_RAD = 0.08
SETTLE_S = 2.0
# Gives up when /clock stops, instead of streaming one target for ever.
CLOCK_STALL_S = 2.0
GRIPPER_SPEED_RAD_S = 0.5

REACHED = "reached"
CANCELLED = "cancelled"
ABORTED = "aborted"
MISSED = "missed"


class MoveItArmGate(Node):
    """Offers MoveIt its two actions and streams them to the arm mux."""

    def __init__(self):
        super().__init__("moveit_arm_gate")
        self._lock = threading.Lock()
        self._mode = ""
        self._stop = StopLatch()
        self._measured = {}
        self._measured_at = 0.0
        self._target = {}
        self._gripper_told = None
        self._busy = set()

        group = ReentrantCallbackGroup()
        latched = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for msg_type, topic, callback, qos in (
            (String, "/arm/control_mode/active", self._mode_cb, 10),
            (JointState, "/arm/joint_states", self._joint_cb, 10),
            (JointState, "/arm/joint_commands/out", self._out_cb, 10),
            (Bool, "/emergency_stop", self._estop_cb, 10),
            (String, TOPIC_SAFETY_STATE, self._safety_cb, latched),
        ):
            self.create_subscription(
                msg_type, topic, callback, qos, callback_group=group
            )
        self._pub = self.create_publisher(JointState, TOPIC_JOINT_COMMANDS_MOVEIT, 10)
        self._arm_server = ActionServer(
            self,
            FollowJointTrajectory,
            "/moveit_arm/follow_joint_trajectory",
            execute_callback=self._run_arm,
            goal_callback=lambda _goal: self._admit("arm"),
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self._gripper_server = ActionServer(
            self,
            ParallelGripperCommand,
            "/moveit_gripper/gripper_cmd",
            execute_callback=self._run_gripper,
            goal_callback=lambda _goal: self._admit("gripper"),
            cancel_callback=lambda _handle: CancelResponse.ACCEPT,
            callback_group=group,
        )
        self.get_logger().info(
            "MoveIt arm gate ready. MoveIt can move the arm only while "
            '/arm/control_mode is "moveit".'
        )

    # ── Inputs ────────────────────────────────────────────────────────────────

    def _mode_cb(self, msg: String) -> None:
        if msg.data in ARM_CONTROL_MODES:
            self._mode = msg.data

    def _joint_cb(self, msg: JointState) -> None:
        measured = {}
        for name, position in zip(msg.name, msg.position):
            key = name if name.startswith("arm_") else f"arm_{name}"
            measured[key] = float(position)
        if all(name in measured for name in ALL_JOINTS):
            self._measured = measured
            self._measured_at = time.monotonic()

    def _out_cb(self, msg: JointState) -> None:
        for name, position in zip(msg.name, msg.position):
            if name in (GRIPPER, "gripper"):
                self._gripper_told = float(position)

    def _estop_cb(self, msg: Bool) -> None:
        self._stop.on_emergency_stop(bool(msg.data))

    def _safety_cb(self, msg: String) -> None:
        self._stop.on_safety_state(msg.data)

    # ── Goals ─────────────────────────────────────────────────────────────────

    def _blocked(self) -> str:
        """Why MoveIt may not move the arm now. Empty when it may."""
        if self._stop.latched:
            return "emergency stop is latched"
        if self._mode != MOVEIT_SOURCE:
            return f'arm mode is "{self._mode or "unknown"}", not "moveit"'
        if time.monotonic() - self._measured_at > JOINT_STATE_TIMEOUT_S:
            return "no fresh /arm/joint_states"
        return ""

    def _admit(self, part: str) -> GoalResponse:
        reason = self._blocked()
        with self._lock:
            if not reason and part in self._busy:
                reason = f"the {part} is still running another goal"
            if not reason:
                self._busy.add(part)
        if reason:
            self.get_logger().warn(f"MoveIt {part} goal refused: {reason}.")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _run_arm(self, handle):
        result = FollowJointTrajectory.Result()
        try:
            trajectory = handle.request.trajectory
            player = self._player(
                trajectory.joint_names,
                [
                    (
                        point.time_from_start.sec
                        + point.time_from_start.nanosec * 1e-9,
                        point.positions,
                        point.velocities,
                    )
                    for point in trajectory.points
                ],
                ARM_JOINTS,
            )
            outcome, detail = self._play(handle, player)
        except TrajectoryError as exc:
            outcome, detail = ABORTED, str(exc)
            result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
        finally:
            self._finish("arm")
        self._close(handle, "arm", outcome, detail)
        result.error_string = detail
        if outcome == REACHED:
            result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        elif outcome == MISSED:
            result.error_code = FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED
        elif result.error_code == FollowJointTrajectory.Result.SUCCESSFUL:
            result.error_code = FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED
        return result

    def _run_gripper(self, handle):
        result = ParallelGripperCommand.Result()
        try:
            command = handle.request.command
            if list(command.name) not in ([], [GRIPPER]) or len(command.position) != 1:
                raise TrajectoryError(f"expected one position for {GRIPPER}")
            start = self._measured[GRIPPER]
            goal = float(command.position[0])
            seconds = max(abs(goal - start) / GRIPPER_SPEED_RAD_S, STREAM_PERIOD_S)
            player = self._player(
                [GRIPPER], [(0.0, [start], []), (seconds, [goal], [])], (GRIPPER,)
            )
            outcome, detail = self._play(handle, player)
        except TrajectoryError as exc:
            outcome, detail = ABORTED, str(exc)
        finally:
            self._finish("gripper")
        # Fingers that stopped early are holding something.
        result.stalled = outcome == MISSED
        result.reached_goal = outcome == REACHED
        result.state.name = [GRIPPER]
        result.state.position = [self._measured[GRIPPER]]
        self._close(handle, "gripper", REACHED if result.stalled else outcome, detail)
        return result

    def _player(self, names, points, allowed) -> TrajectoryPlayer:
        player = TrajectoryPlayer(names, points)
        unknown = set(player.names) - set(allowed)
        if unknown:
            raise TrajectoryError(f"unexpected joints {sorted(unknown)}")
        error = player.start_error(self._measured)
        if error > START_TOLERANCE_RAD:
            raise TrajectoryError(
                f"trajectory starts {error:.3f} rad from the measured arm"
            )
        return player

    def _finish(self, part: str) -> None:
        with self._lock:
            self._busy.discard(part)

    def _close(self, handle, part: str, outcome: str, detail: str) -> None:
        if outcome == REACHED:
            handle.succeed()
            return
        self.get_logger().warn(f"MoveIt {part} goal {outcome}: {detail}.")
        if outcome == CANCELLED:
            handle.canceled()
        else:
            handle.abort()

    # ── Streaming ─────────────────────────────────────────────────────────────

    def _play(self, handle, player: TrajectoryPlayer):
        """Stream until the joints arrive. Return ``(outcome, detail)``."""
        self._seed_target(player.names)
        started = last_ros = self._ros_seconds()
        last_moved_wall = time.monotonic()
        while rclpy.ok():
            reason = self._blocked()
            if reason:
                return ABORTED, reason
            if handle.is_cancel_requested:
                return CANCELLED, "cancelled by the client"
            now = self._ros_seconds()
            if now > last_ros:
                last_ros, last_moved_wall = now, time.monotonic()
            elif time.monotonic() - last_moved_wall > CLOCK_STALL_S:
                return ABORTED, "the ROS clock stopped"
            elapsed = now - started
            self._stream(player.sample(elapsed))
            if elapsed >= player.duration:
                error = player.goal_error(self._measured)
                if error <= GOAL_TOLERANCE_RAD:
                    return REACHED, ""
                if elapsed >= player.duration + SETTLE_S:
                    return MISSED, f"stopped {error:.3f} rad from the goal"
            time.sleep(STREAM_PERIOD_S)
        return ABORTED, "shutting down"

    def _ros_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _seed_target(self, moving) -> None:
        """Fill in the joints this goal does not move.

        The arm driver reads a missing joint as zero, so every command must
        name all six. A joint that still sits near its last target keeps that
        target, so it does not sag a little with every goal. A gripper that was
        told to close further than it could keeps pressing.
        """
        with self._lock:
            for name in ALL_JOINTS:
                measured = self._measured[name]
                kept = self._target.get(name, measured)
                if name == GRIPPER and self._gripper_told is not None:
                    kept = keep_grip(self._gripper_told, measured)
                    near = True
                else:
                    near = abs(kept - measured) <= GOAL_TOLERANCE_RAD
                if not self._busy_joint(name, moving):
                    self._target[name] = kept if near else measured

    def _busy_joint(self, name, moving) -> bool:
        """True when the other part's running goal owns this joint."""
        part = "gripper" if name == GRIPPER else "arm"
        return name not in moving and part in self._busy

    def _stream(self, positions) -> None:
        with self._lock:
            self._target.update(positions)
            target = dict(self._target)
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(ALL_JOINTS)
        msg.position = [target[name] for name in ALL_JOINTS]
        self._pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MoveItArmGate()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
