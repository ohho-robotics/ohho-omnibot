"""agent_node — Mind on the robot: turns a request into a plan and reports
what really happened.

Runs the ``AgentHarness`` from ``agent_engine``. Every action is a plan for the
Autonomy manager, and the harness waits for the manager's checked result. This
node publishes no motor commands and no control modes.

  /agent/goal                  <- what a person asks, in words. While a question
                                  is open it is the answer. "stop" ends the task
  /agent/human_response        <- an answer only
  /agent/world_state           <- from world_state_node
  /ohho/autonomy/state, /log   <- the manager's results
  /ohho/control/state          <- whether a person holds control
  /emergency_stop              <- drops every goal

  /mission/command             -> "autonomy run <plan>" and answers
  /mission/cancel              -> ends the plan this node started
  /ai/status                   -> one sentence for each thing that happened
  /ai/response_needed          -> a question for the person
  /agent/loop_trace            -> every step of the loop, as JSON

A tick can take seconds (a language model), so it runs in a single-worker
thread and the timer skips while one is in flight. Requires
``pip install -e agent_engine``, like the other ``*_engine`` packages.
"""

import json
import os
import re
import time
from concurrent.futures import ThreadPoolExecutor

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from agent_engine.autonomy import AutonomyLink, robot_tools
from agent_engine.core.blackboard import WorldState
from agent_engine.core.harness import AgentHarness
from agent_engine.core.loop_trace import LoopTraceRecorder
from agent_engine.core.tools import ToolRegistry
from agent_engine.core.types import Goal, GoalStatus, HarnessPhase
from agent_engine.memory.working_memory import WorkingMemory
from agent_engine.reasoners.claude_tool_caller import ClaudeToolCallingReasoner
from agent_engine.reasoners.scripted_brain import ScriptedBrain
from agent_engine.reasoning.factory import build_reasoning_router

LATCHED = QoSProfile(
    depth=100,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)
ARM_FRESH_S = 1.0
RESTING = (HarnessPhase.IDLE, HarnessPhase.WAIT_RESULT, HarnessPhase.WAIT_HUMAN)
MAX_PHASES = 20
# Matched before any model sees the text. The physical stop stays the safe one.
STOP = re.compile(
    r"(please\s+)?(stop|cancel|halt|abort)(\s+(it|that|now|everything|please))*[.!]*",
    re.IGNORECASE,
)
ENDINGS = {
    GoalStatus.SUCCEEDED: "Done.",
    GoalStatus.FAILED: "Not done.",
    GoalStatus.CANCELLED: "Stopped:",
    GoalStatus.UNCONFIRMED: "Nothing to confirm, the robot did not act.",
}


def load_places(path: str) -> dict:
    """Named places as ``{name: (x, y, yaw)}``, from the manager's own file."""
    with open(path, encoding="utf-8") as file:
        found = yaml.safe_load(file)["locations"]
    return {
        name: (float(at["x"]), float(at["y"]), float(at.get("yaw", 0.0)))
        for name, at in found.items()
    }


class AgentNode(Node):
    def __init__(self) -> None:
        super().__init__("agent_node")
        self.declare_parameter("agent_hz", 1.0)
        self.declare_parameter("max_steps_per_goal", 12)
        self.declare_parameter("anthropic_api_key", "")
        self.declare_parameter("prefer_local_reasoning", False)
        self.declare_parameter("replay_dataset_path", "~/datasets/agent_episodes")
        self.declare_parameter("entity_memory_path", "~/.omnibot/entity_memory.json")
        self.declare_parameter("environment", "real")
        self.declare_parameter("use_scripted_brain", True)
        self.declare_parameter("loop_trace_path", "~/.omnibot/agent_loop_trace.jsonl")

        self._latest_world = WorldState()
        trace_path = str(self.get_parameter("loop_trace_path").value)
        self._pub_trace = self.create_publisher(String, "/agent/loop_trace", 10)
        self._trace = LoopTraceRecorder(
            path=trace_path,
            on_event=lambda line: self._pub_trace.publish(String(data=line)),
        )

        self._pub_mission = self.create_publisher(String, "/mission/command", 10)
        self._pub_cancel = self.create_publisher(String, "/mission/cancel", 10)
        self._pub_human = self.create_publisher(String, "/ai/response_needed", 10)
        self._pub_status = self.create_publisher(String, "/ai/status", 10)

        places_file = os.path.join(
            get_package_share_directory("omnibot_hybrid"),
            "config",
            "named_locations.yaml",
        )
        self._places = load_places(
            self.declare_parameter("places_file", places_file).value
        )
        self._carry = (False, float("-inf"))
        self._link = AutonomyLink(
            send=lambda text: self._pub_mission.publish(String(data=text)),
            cancel=lambda: self._pub_cancel.publish(String(data="cancel")),
            ask=lambda text: self._pub_human.publish(String(data=text)),
            say=self._say,
        )
        self._harness = self._build_harness()

        self.create_subscription(String, "/agent/world_state", self._on_world, 10)
        self.create_subscription(String, "/agent/goal", self._on_command, 10)
        self.create_subscription(Bool, "/emergency_stop", self._on_estop, 10)
        self.create_subscription(
            String, "/agent/human_response", self._on_human_response, 10
        )

        for topic, use in (
            ("/ohho/autonomy/state", self._link.on_state),
            ("/ohho/autonomy/log", self._link.on_log),
            ("/ohho/control/state", self._link.on_control),
        ):
            self.create_subscription(
                String, topic, lambda msg, use=use: use(msg.data), LATCHED
            )
        self.create_subscription(String, "/arm/activity", self._on_arm, 10)

        self._worker = ThreadPoolExecutor(max_workers=1)
        self._busy = False
        hz = float(self.get_parameter("agent_hz").value)
        self.create_timer(1.0 / max(hz, 0.1), self._on_timer)
        self.get_logger().info(f"agent_node ticking the harness at {hz} Hz")

    # -- Perceptor port ----------------------------------------------------
    def perceive(self) -> WorldState:
        return self._latest_world

    # -- subscriptions -----------------------------------------------------
    def _on_world(self, msg: String) -> None:
        try:
            self._latest_world = WorldState.from_dict(json.loads(msg.data))
        except (ValueError, TypeError) as exc:
            self.get_logger().warning(f"bad /agent/world_state: {exc}")

    def _on_command(self, msg: String) -> None:
        text = msg.data.strip()
        if not text:
            return
        if STOP.fullmatch(text):
            # A person's stop ends whatever runs, whoever started it, and does
            # not wait for the next tick.
            self._pub_cancel.publish(String(data="cancel"))
            idle = self._harness.current_goal is None
            self._harness.request_cancel("you asked me to stop")
            self._link.stop()
            if idle:
                self._say("Stopped. I was not doing anything myself.")
        elif self._link.asking or self._harness.phase is HarnessPhase.WAIT_HUMAN:
            self._answer(text)
        else:
            self._say(f"Heard: {text}")
            self._harness.submit_goal(text)

    def _answer(self, text: str) -> None:
        if not self._link.answer(text):
            self._harness.provide_human_response(text)

    def _on_arm(self, msg: String) -> None:
        try:
            carry = json.loads(msg.data).get("carry") is True
        except (ValueError, AttributeError):
            return
        self._carry = (carry, time.monotonic())

    def _on_estop(self, msg: Bool) -> None:
        self._harness.set_emergency_stop(bool(msg.data))

    def _on_human_response(self, msg: String) -> None:
        self._answer(msg.data)

    # -- telling the person ------------------------------------------------
    def _say(self, text: str) -> None:
        self.get_logger().info(text)
        self._pub_status.publish(String(data=text))

    def _on_outcome(self, goal: Goal, text: str) -> None:
        self._say(f"{ENDINGS[goal.status]} {text}".strip())

    # -- the tick loop -----------------------------------------------------
    def _on_timer(self) -> None:
        if self._busy:
            return
        self._busy = True
        self._worker.submit(self._tick)

    def _tick(self) -> None:
        try:
            # On to the next point where only the robot or a person can help.
            for _ in range(MAX_PHASES):
                self._harness.tick()
                if self._harness.phase in RESTING:
                    break
        except Exception as exc:  # noqa: BLE001 — a tick must never kill the node
            self.get_logger().error(f"harness tick failed: {exc}")
            self._harness.fail_current(f"I ran into an error: {exc}")
        finally:
            self._busy = False

    # -- harness assembly --------------------------------------------------
    def _build_harness(self) -> AgentHarness:
        tools = self._build_tools()
        reasoner = self._build_reasoner(tools)

        memory = self._build_memory()
        reflector, verifier = self._build_learning_adapters()

        return AgentHarness(
            self,  # node implements the Perceptor port
            reasoner,
            tools,
            memory=memory,
            reflector=reflector,
            verifier=verifier,
            max_steps_per_goal=int(self.get_parameter("max_steps_per_goal").value),
            logger=lambda m: self.get_logger().info(m),
            trace=self._trace,
            on_outcome=self._on_outcome,
        )

    def _build_reasoner(self, tools: ToolRegistry):
        api_key = (
            str(self.get_parameter("anthropic_api_key").value)
            or os.environ.get("ANTHROPIC_API_KEY", "")
        ).strip()
        use_scripted = bool(self.get_parameter("use_scripted_brain").value)
        if use_scripted or not api_key:
            self.get_logger().info(
                "agent_node using ScriptedBrain (offline, a few phrases)"
            )
            return ScriptedBrain(self._places, lambda: self._link.saved_plans)
        prefer_local = bool(self.get_parameter("prefer_local_reasoning").value)
        router = build_reasoning_router(api_key=api_key, prefer_local=prefer_local)
        self.get_logger().info("agent_node using ClaudeToolCallingReasoner")
        return ClaudeToolCallingReasoner(router, tools)

    def _build_tools(self) -> ToolRegistry:
        return robot_tools(
            self._link,
            self._places,
            ask=lambda text: self._pub_human.publish(String(data=text)),
            describe=lambda: self._latest_world.summarize(),
            folded=self._arm_folded,
        )

    def _arm_folded(self) -> bool:
        folded, at = self._carry
        return folded and time.monotonic() - at < ARM_FRESH_S

    def _build_memory(self) -> WorkingMemory:
        entity = None
        try:
            from omnibot_orchestration.memory.entity_memory import EntityMemory

            entity = EntityMemory(str(self.get_parameter("entity_memory_path").value))
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f"entity memory unavailable: {exc}")
        episode_source = None
        try:
            from agent_engine.integrations.learning_engine import ReplayMemorySource
            from learning_engine.data.replay_dataset import ReplayDataset

            ds = ReplayDataset(
                str(self.get_parameter("replay_dataset_path").value),
                store_images=False,
            )
            episode_source = ReplayMemorySource(ds)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().info(f"episodic memory source unavailable: {exc}")
        return WorkingMemory(entity_store=entity, episode_source=episode_source)

    def _build_learning_adapters(self):
        """Reflector (+ episode persistence) and safety verifier from
        learning_engine; both optional so the node runs without it installed."""
        reflector = verifier = None
        try:
            from agent_engine.integrations.learning_engine import (
                EvaluatorReflector,
                WorldStateVerifier,
            )
            from learning_engine.data.replay_dataset import ReplayDataset

            ds = ReplayDataset(
                str(self.get_parameter("replay_dataset_path").value),
                store_images=False,
            )
            reflector = EvaluatorReflector(
                dataset=ds,
                environment=str(self.get_parameter("environment").value),
            )
            verifier = WorldStateVerifier(named_locations=self._places)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f"learning_engine adapters unavailable (no reflection/verify): {exc}"
            )
        return reflector, verifier


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AgentNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
