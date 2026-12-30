"""AgentHarness — the continuous perceive→reason→act→reflect loop.

This is the deliberative "brain" that turns OmniBot from a one-shot command
executor into a continuously-operating agent. It runs a small state machine,
one transition per :meth:`tick` (so a ROS timer or a test can drive it):

    IDLE ──goal──► PERCEIVE ──► PLAN ──► ACT ──► MONITOR ──┐
                                          │ ▲              │
                                          ▼ │              │
                                      WAIT_RESULT          │
      ▲                            │                       │
      │                            ├─ goal_complete/give_up┤
      │                            ├─ ask_human ─► WAIT_HUMAN
      │                            │                       │ (budget left)
      └── REMEMBER ◄── REFLECT ◄───┴──────────◄────────────┘ loop to PERCEIVE

Design choices:
  * One phase per ``tick`` keeps each step cheap and the machine observable;
    the expensive work (LLM planning, tool I/O) is isolated to PLAN/ACT.
  * MONITOR loops back to PERCEIVE so the agent re-grounds in fresh state
    every cycle — the heart of continuous, closed-loop behaviour. A per-goal
    step budget bounds the loop; the reasoner ends it via ``goal_complete``.
  * A started action is not a finished one. While a tool result is pending the
    loop stays in WAIT_RESULT, and nothing is planned on top of it.
  * Whether a goal succeeded is decided here, by :meth:`_verdict`, from the
    results of the actions. The reasoner can end a goal but not pass it.
  * Emergency-stop and human-checkpoint are first-class interrupts.
  * Every dependency is an injected port (see ``core.interfaces``) so the
    loop is fully unit-testable with stubs.
"""

from __future__ import annotations

import json
from collections import deque
from dataclasses import replace
from typing import Callable, Deque, List, Optional, Tuple, Union

from .blackboard import WorldState
from .interfaces import (
    MemoryPort,
    Perceptor,
    Reasoner,
    Reflector,
    VerifierPort,
)
from .tools import ToolRegistry
from .loop_trace import LoopTraceRecorder
from .types import (
    Goal,
    GoalStatus,
    HarnessPhase,
    Pending,
    Plan,
    Reflection,
    TickReport,
    ToolCall,
    ToolResult,
)

Logger = Callable[[str], None]
OnOutcome = Callable[[Goal, str], None]


class AgentHarness:
    """The deliberative control loop. Wire ports in; call :meth:`tick`."""

    def __init__(
        self,
        perceptor: Perceptor,
        reasoner: Reasoner,
        tools: ToolRegistry,
        *,
        memory: Optional[MemoryPort] = None,
        reflector: Optional[Reflector] = None,
        verifier: Optional[VerifierPort] = None,
        max_steps_per_goal: int = 12,
        logger: Optional[Logger] = None,
        trace: Optional[LoopTraceRecorder] = None,
        on_outcome: Optional[OnOutcome] = None,
    ) -> None:
        self.perceptor = perceptor
        self.reasoner = reasoner
        self.tools = tools
        self.memory = memory
        self.reflector = reflector
        self.verifier = verifier
        self.max_steps_per_goal = max_steps_per_goal
        self._log = logger or (lambda _m: None)
        self._trace = trace
        # Told how every goal ended: the goal, with its status, and why.
        self._on_outcome = on_outcome or (lambda _goal, _text: None)

        self.phase: HarnessPhase = HarnessPhase.IDLE
        self.current_goal: Optional[Goal] = None
        self.world: Optional[WorldState] = None
        self._queue: Deque[Goal] = deque()
        self._plan: Optional[Plan] = None
        self._approved_calls: List[ToolCall] = []
        self._history: List[ToolResult] = []
        # Results of tools that act on the world, for the verdict.
        self._actions: List[Tuple[ToolCall, ToolResult]] = []
        self._todo: Deque[ToolCall] = deque()  # calls of this plan still to run
        self._pending: Optional[Tuple[ToolCall, Pending]] = None
        self._outcome = ""
        self._step = 0
        self._estop = False
        self._cancel_reason: Optional[str] = None
        self._human_reply: Optional[str] = None
        self.last_reflection: Optional[Reflection] = None

    # ------------------------------------------------------------------
    # Control surface (called from ROS subscriptions / operators)
    # ------------------------------------------------------------------
    def submit_goal(self, goal: Union[Goal, str]) -> Goal:
        g = Goal(text=goal) if isinstance(goal, str) else goal
        if self._estop:
            g.status = GoalStatus.CANCELLED
            self._log(f"goal refused, emergency stop is active: {g.text!r}")
            self._on_outcome(g, "the emergency stop is on")
            return g
        self._queue.append(g)
        self._log(f"goal queued: {g.text!r} ({g.id})")
        return g

    @property
    def pending_goals(self) -> int:
        return len(self._queue)

    def set_emergency_stop(self, engaged: bool) -> None:
        self._estop = engaged
        if engaged:
            # A goal queued before the stop must not start when it is released.
            self._drop_queue("emergency stop")
        self._log(f"emergency stop {'ENGAGED' if engaged else 'cleared'}")

    def cancel_current(self, reason: str = "operator cancel") -> None:
        if self.current_goal is None:
            return
        self._abort_current(reason)
        self.phase = HarnessPhase.IDLE

    def request_cancel(self, reason: str) -> None:
        """Drop every waiting goal now, and the current one at the next tick.

        Safe to call while another thread is inside :meth:`tick`.
        """
        self._cancel_reason = reason
        self._drop_queue(reason)

    def fail_current(self, reason: str) -> None:
        """End the current goal as failed, for example after an error."""
        if self.current_goal is None:
            return
        self._abort_current(reason, GoalStatus.FAILED)
        self.phase = HarnessPhase.IDLE

    def _drop_queue(self, reason: str) -> None:
        while self._queue:
            dropped = self._queue.popleft()
            dropped.status = GoalStatus.CANCELLED
            self._log(f"goal {dropped.id} dropped: {reason}")
            self._on_outcome(dropped, reason)

    def provide_human_response(self, text: str) -> None:
        """Answer an outstanding ``ask_human`` checkpoint; loop resumes."""
        self._human_reply = text
        self._log(f"human response received: {text!r}")

    # ------------------------------------------------------------------
    # The loop
    # ------------------------------------------------------------------
    def tick(self) -> TickReport:
        ran = self.phase
        # Global interrupt: e-stop overrides everything except idling.
        if self._estop and self.phase is not HarnessPhase.IDLE:
            self._abort_current("emergency stop")
            self.phase = HarnessPhase.IDLE
            return self._report(ran, HarnessPhase.IDLE, "emergency stop active")
        reason, self._cancel_reason = self._cancel_reason, None
        if reason is not None and self.current_goal is not None:
            self.cancel_current(reason)
            return self._report(ran, HarnessPhase.IDLE, reason)

        handler = {
            HarnessPhase.IDLE: self._tick_idle,
            HarnessPhase.PERCEIVE: self._tick_perceive,
            HarnessPhase.PLAN: self._tick_plan,
            HarnessPhase.VERIFY: self._tick_verify,
            HarnessPhase.ACT: self._tick_act,
            HarnessPhase.WAIT_RESULT: self._tick_wait_result,
            HarnessPhase.MONITOR: self._tick_monitor,
            HarnessPhase.REFLECT: self._tick_reflect,
            HarnessPhase.REMEMBER: self._tick_remember,
            HarnessPhase.WAIT_HUMAN: self._tick_wait_human,
        }[self.phase]

        nxt, detail, results = handler()
        self.phase = nxt
        return self._report(ran, nxt, detail, results)

    def run_until_idle(self, max_ticks: int = 200) -> List[TickReport]:
        """Drive the machine until it idles or blocks on a human.

        Convenience for sim smoke-tests and unit tests; the ROS node calls
        :meth:`tick` from a timer instead.
        """
        reports: List[TickReport] = []
        for _ in range(max_ticks):
            if self.phase is HarnessPhase.WAIT_HUMAN and self._human_reply is None:
                break
            if self._estop and self.phase is HarnessPhase.IDLE:
                break  # estopped: nothing starts
            if (
                self.phase is HarnessPhase.IDLE
                and not self._queue
                and self.current_goal is None
            ):
                break
            reports.append(self.tick())
        return reports

    # ------------------------------------------------------------------
    # Phase handlers — each returns (next_phase, detail, tool_results)
    # ------------------------------------------------------------------
    def _tick_idle(self):
        if self._estop or not self._queue:
            return HarnessPhase.IDLE, "idle", []
        self.current_goal = self._queue.popleft()
        self.current_goal.status = GoalStatus.ACTIVE
        self._clear_attempt()
        self.last_reflection = None
        self._log(f"starting goal {self.current_goal.id}: {self.current_goal.text!r}")
        return HarnessPhase.PERCEIVE, f"begin {self.current_goal.text!r}", []

    def _tick_perceive(self):
        self.world = self.perceptor.perceive()
        self._trace_step("perceive", "perceived world state")
        if self.world.emergency_stop:
            self._estop = True
            self._abort_current("emergency stop in world state")
            return HarnessPhase.IDLE, "estop from world state", []
        return HarnessPhase.PLAN, "perceived world state", []

    def _tick_plan(self):
        assert self.current_goal is not None and self.world is not None
        context = (
            self.memory.context_for(self.current_goal, self.world)
            if self.memory
            else ""
        )
        plan = self.reasoner.plan(
            self.current_goal, self.world, context, tuple(self._history)
        )
        self._plan = plan
        self._approved_calls = []
        self._trace_step(
            "reason",
            plan.rationale or "planned",
            calls=[c.tool for c in plan.calls],
            goal_complete=plan.goal_complete,
            give_up=plan.give_up,
        )

        if plan.ask_human:
            self._human_reply = None  # an old reply must not answer this
            if "ask_human" in self.tools:
                self.tools.dispatch(ToolCall("ask_human", {"question": plan.ask_human}))
            return HarnessPhase.WAIT_HUMAN, f"ask human: {plan.ask_human}", []
        if plan.goal_complete:
            return HarnessPhase.REFLECT, "reasoner: goal complete", []
        if plan.give_up:
            return HarnessPhase.REFLECT, "reasoner: give up", []
        if plan.calls:
            return HarnessPhase.VERIFY, plan.rationale or "verify plan", []
        return HarnessPhase.ACT, plan.rationale or "execute plan", []

    def _tick_verify(self):
        assert self._plan is not None
        approved: List[ToolCall] = []
        blocked: List[str] = []
        for call in self._plan.calls:
            if self.verifier is not None:
                allowed, _, reason = self.verifier.verify(
                    call.tool, dict(call.args), self.world or WorldState()
                )
            else:
                allowed, reason = True, "no verifier configured"
            if allowed:
                approved.append(call)
            else:
                blocked.append(f"{call.tool}: {reason}")
                self._log(f"verifier blocked {call.tool}: {reason}")
            if not allowed:
                refused = ToolResult(False, f"blocked by safety gate: {blocked[-1]}")
                self._history.append(refused)
                self._actions.append((call, refused))
        self._approved_calls = approved
        self._trace_step(
            "verify",
            "plan verified" if approved else "plan rejected",
            approved=len(approved),
            blocked=blocked,
        )
        if not approved:
            return HarnessPhase.REFLECT, "plan rejected by verifier", []
        return HarnessPhase.ACT, f"verified {len(approved)} call(s)", []

    def _tick_act(self):
        self._todo = deque(self._approved_calls)
        tools = [call.tool for call in self._todo]
        self._trace_step("act", f"running {len(tools)} call(s)", tools=tools)
        self._step += 1
        return self._run_calls([])

    def _tick_wait_result(self):
        assert self._pending is not None
        call, pending = self._pending
        result = pending.poll()
        if result is None:
            return HarnessPhase.WAIT_RESULT, f"waiting for {call.tool}", []
        self._pending = None
        self._record(call, result)
        return self._run_calls([result])

    def _run_calls(self, results: List[ToolResult]):
        """Run the calls of this plan in order. Stop at a pending or failed one."""
        while self._todo and not (results and not results[-1].ok):
            call = self._todo.popleft()
            result = self._dispatch_guarded(call)
            if isinstance(result, Pending):
                self._pending = (call, result)
                return HarnessPhase.WAIT_RESULT, f"started {call.tool}", results
            self._record(call, result)
            results.append(result)
        self._todo.clear()
        return HarnessPhase.MONITOR, f"{len(results)} result(s)", results

    def _record(self, call: ToolCall, result: ToolResult) -> None:
        self._trace_step("result", result.output, tool=call.tool, ok=result.ok)
        self._history.append(result)
        if call.tool in self.tools and self.tools.get(call.tool).acts:
            self._actions.append((call, result))

    def _tick_monitor(self):
        if self._step >= self.max_steps_per_goal:
            return HarnessPhase.REFLECT, "step budget exhausted", []
        # Continuous loop: re-perceive and plan again with fresh state.
        return HarnessPhase.PERCEIVE, "re-perceive", []

    def _tick_reflect(self):
        assert self.current_goal is not None and self.world is not None
        status, text = self._verdict()
        # The reflector labels the episode for learning, so it must see this.
        self.current_goal.status = status
        passed = status is GoalStatus.SUCCEEDED
        if self.reflector is not None:
            refl = self.reflector.reflect(
                self.current_goal, self.world, tuple(self._history)
            )
            if passed and not refl.success:
                status = GoalStatus.FAILED
                text = refl.analysis or refl.summary or text
            elif refl.success and not passed:
                refl = replace(refl, success=False, summary=text, learned_objects={})
        else:
            refl = Reflection(passed, 0.8 if passed else 0.2, text)
        self.last_reflection, self._outcome = refl, text
        self._trace_step(
            "reflect",
            f"reflection success={refl.success}",
            success=refl.success,
            status=status.value,
            summary=text,
        )
        self.current_goal.status = status
        return HarnessPhase.REMEMBER, f"reflection success={refl.success}", []

    def _tick_remember(self):
        if self.memory is not None and self.current_goal and self.last_reflection:
            self.memory.record_outcome(self.current_goal, self.last_reflection)
        if self.current_goal is not None:
            self._on_outcome(self.current_goal, self._outcome)
        self._end_goal()
        return HarnessPhase.IDLE, "goal done", []

    def _tick_wait_human(self):
        if self._human_reply is None:
            return HarnessPhase.WAIT_HUMAN, "awaiting human", []
        self._history.append(ToolResult(True, f"human said: {self._human_reply}"))
        self._human_reply = None
        return HarnessPhase.PERCEIVE, "resumed after human reply", []

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def _dispatch_guarded(self, call: ToolCall) -> Union[ToolResult, Pending]:
        """Dispatch a tool call, gating low-level actuation through the
        safety verifier when one is configured."""
        spec = self.tools._tools.get(call.tool)
        if spec is not None and spec.low_level and self.verifier is not None:
            allowed, safe_args, reason = self.verifier.verify(
                call.tool, dict(call.args), self.world or WorldState()
            )
            if not allowed:
                self._log(f"verifier blocked {call.tool}: {reason}")
                return ToolResult(False, f"blocked by safety gate: {reason}")
            call = ToolCall(call.tool, safe_args)
        return self.tools.dispatch(call)

    def _trace_step(self, step: str, detail: str, **extra: object) -> None:
        if self._trace is not None:
            self._trace.record(step, self.current_goal, detail, **extra)

    def _verdict(self) -> Tuple[GoalStatus, str]:
        """How the goal ended, from what the robot confirmed.

        A failed action counts until the same action succeeds. What the
        reasoner believes is never enough for a success.
        """
        failed = {}
        for call, result in self._actions:
            key = (call.tool, json.dumps(call.args, sort_keys=True, default=str))
            failed.pop(key, None)
            if not result.ok:
                failed[key] = result.output
        if failed:
            return GoalStatus.FAILED, " ".join(failed.values())
        plan = self._plan
        if plan is not None and plan.give_up:
            return GoalStatus.FAILED, plan.rationale or "I could not do it."
        if plan is None or not plan.goal_complete:
            return GoalStatus.FAILED, f"Not finished after {self._step} steps."
        if not self._actions:
            return GoalStatus.UNCONFIRMED, plan.rationale
        return GoalStatus.SUCCEEDED, " ".join(r.output for _, r in self._actions if r.ok)

    def _abort_current(
        self, reason: str, status: GoalStatus = GoalStatus.CANCELLED
    ) -> None:
        goal = self.current_goal
        if goal is not None:
            if "cancel_mission" in self.tools:
                self.tools.dispatch(ToolCall("cancel_mission", {}))
            goal.status = status
            self._log(f"goal {goal.id} {status.value}: {reason}")
            self._trace_step("end", reason, status=status.value)
        self._end_goal()
        if goal is not None:
            self._on_outcome(goal, reason)

    def _end_goal(self) -> None:
        self.current_goal = None
        self._clear_attempt()

    def _clear_attempt(self) -> None:
        self._plan = None
        self._approved_calls = []
        self._history = []
        self._actions = []
        self._todo.clear()
        self._pending = None
        self._outcome = ""
        self._step = 0

    def _report(
        self,
        ran: HarnessPhase,
        nxt: HarnessPhase,
        detail: str,
        results: Optional[List[ToolResult]] = None,
    ) -> TickReport:
        return TickReport(
            phase=ran,
            next_phase=nxt,
            goal_id=self.current_goal.id if self.current_goal else None,
            detail=detail,
            tool_results=results or [],
        )
