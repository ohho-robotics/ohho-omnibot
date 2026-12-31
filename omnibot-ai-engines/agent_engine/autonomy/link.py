"""Send a plan to the Autonomy manager and wait for what really happened.

No ROS imports. ``agent_node`` passes in the texts of these topics:

``/ohho/autonomy/state``  -> :meth:`AutonomyLink.on_state`
``/ohho/autonomy/log``    -> :meth:`AutonomyLink.on_log`
``/ohho/control/state``   -> :meth:`AutonomyLink.on_control`

A plan counts as done only when the manager says so and no step was skipped.
Silence, a refusal, a lost connection and a skipped step are all failures.
Callbacks and ``poll`` run in different threads, hence the lock.
"""

from __future__ import annotations

import json
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Union

from ..core.types import Pending, ToolResult

ACTIVE = ("running", "paused")
# The manager sends its state at least once a second.
LOST_S = 5.0
# How long a plan may take to show up in the manager's state.
ACCEPT_S = 10.0
# A refusal may be meant for somebody else's command. Look once more first.
REFUSAL_S = 1.0
# How long a question may stay open before the plan is ended.
ANSWER_S = 300.0

ANSWERS = {
    "retry": ("retry", "try again", "again", "try it again"),
    "skip": ("skip", "skip it"),
    "end": ("end", "end it", "give up"),
    "done": ("done", "yes", "it worked", "yes it worked", "yes it did"),
}


def _document(raw: str) -> Dict[str, Any]:
    try:
        found = json.loads(raw)
    except (TypeError, ValueError):
        return {}
    return found if isinstance(found, dict) else {}


def _plain(text: str) -> str:
    kept = "".join(c if c.isalnum() or c in "_- " else " " for c in text.lower())
    return " ".join(kept.split())


class _Sent:
    """One plan on its way through the manager."""

    def __init__(self, name: str, ids: Optional[frozenset], now: float) -> None:
        self.name = name
        self.ids = ids  # None for a saved plan: its steps are not known here
        self.sent_at = now
        self.started = False
        self.refusal = ""
        self.refused_at = 0.0
        self.trouble = ""  # the last thing that went wrong
        self.states: Dict[str, str] = {}
        self.question: Optional[tuple] = None
        self.asked_at = 0.0


class AutonomyLink:
    def __init__(
        self,
        send: Callable[[str], None],
        cancel: Callable[[], None],
        ask: Callable[[str], None],
        say: Callable[[str], None] = lambda _text: None,
        clock: Callable[[], float] = time.monotonic,
        answer_s: float = ANSWER_S,
    ) -> None:
        self._send = send
        self._cancel = cancel
        self._ask = ask
        self._say = say
        self._clock = clock
        self._answer_s = answer_s
        self._lock = threading.RLock()
        self._state: Dict[str, Any] = {}
        self._state_at = float("-inf")
        self._held = False
        self._sent: Optional[_Sent] = None
        self._dropped: set = set()  # step ids of plans given up on

    # -- what the manager reports ------------------------------------------
    def on_state(self, raw: str) -> None:
        state = _document(raw)
        if not isinstance(state.get("state"), str):
            return
        with self._lock:
            self._state, self._state_at = state, self._clock()
            ids = self._step_ids()
            if state["state"] in ACTIVE and ids & self._dropped:
                # It started after we gave up on it. Nobody is waiting for it.
                self._cancel()
            sent = self._sent
            if sent is None or not self._is_ours(sent):
                return
            sent.started = True
            self._note_steps(sent)
            self._note_question(sent)

    def on_log(self, raw: str) -> None:
        entry = _document(raw)
        text = str(entry.get("text") or "")
        with self._lock:
            sent = self._sent
            if sent is None or not text:
                return
            if entry.get("kind") == "refused":
                if not sent.started:
                    text = text.removeprefix("Not done: ")
                    sent.refusal = f"The robot refused: {text}."
                    sent.refused_at = self._clock()
            elif entry.get("kind") == "failed" and entry.get("step") in (
                sent.ids or sent.states
            ):
                sent.trouble = text

    def on_control(self, raw: str) -> None:
        held = _document(raw).get("held")
        if isinstance(held, bool):
            self._held = held

    # -- what Mind asks for ------------------------------------------------
    @property
    def saved_plans(self) -> List[str]:
        """Plans the manager can start by name."""
        return [str(name) for name in self._state.get("plans") or []]

    @property
    def asking(self) -> bool:
        """The manager waits for a person's answer about our plan."""
        sent = self._sent
        return sent is not None and sent.question is not None

    def run(self, plan: Dict[str, Any]) -> Union[Pending, ToolResult]:
        """Send a plan. The result comes from ``poll``, once the robot has one."""
        ids = frozenset(step["id"] for step in plan["subtasks"])
        return self._start("plan", ids, f"autonomy run {json.dumps(plan)}")

    def start_saved(self, name: str) -> Union[Pending, ToolResult]:
        """Start one of the manager's own plans."""
        known = self.saved_plans
        if self._fresh() and name not in known:
            return ToolResult(
                False,
                f'There is no saved plan "{name}". '
                f"Saved plans: {', '.join(known) or 'none'}.",
            )
        return self._start(name, None, f"autonomy start {name}")

    def _start(self, name, ids, command) -> Union[Pending, ToolResult]:
        with self._lock:
            reason = self._why_not()
            if reason:
                return ToolResult(False, reason)
            sent = self._sent = _Sent(name, ids, self._clock())
            self._send(command)
        return Pending(lambda: self._poll(sent))

    def answer(self, text: str) -> bool:
        """Pass a person's answer on. False when nothing was asked."""
        with self._lock:
            sent = self._sent
            if sent is None or sent.question is None:
                return False
            options = sent.question[2]
            said = _plain(text)
            chosen = next(
                (o for o in options if said == o or said in ANSWERS.get(o, ())), None
            )
            if chosen is None:
                self._ask(f"Please answer with one of these: {', '.join(options)}.")
            else:
                self._send(f"autonomy {chosen}")
            return True

    def stop(self) -> bool:
        """End our plan, and only ours: /mission/cancel ends anybody's."""
        with self._lock:
            sent, self._sent = self._sent, None
            if sent is None:
                return False
            self._drop(sent)
            return True

    # -- deciding what happened --------------------------------------------
    def _poll(self, sent: _Sent) -> Optional[ToolResult]:
        with self._lock:
            if self._sent is not sent:
                return ToolResult(False, "The plan was stopped.")
            result = self._judge(sent)
            if result is not None:
                self._sent = None
            return result

    def _judge(self, sent: _Sent) -> Optional[ToolResult]:
        now = self._clock()
        if not sent.started:
            if sent.refusal and now - sent.refused_at >= REFUSAL_S:
                self._drop(sent)
                return ToolResult(False, sent.refusal)
            if now - sent.sent_at < ACCEPT_S:
                return None
            self._drop(sent)
            return ToolResult(
                False, self._why_not() or "The robot did not take the plan."
            )
        if not self._fresh():
            self._drop(sent)
            return ToolResult(
                False,
                "Lost contact with the Autonomy manager, so nobody knows how it "
                "ended. The robot may still be moving.",
            )
        if not self._is_ours(sent):
            return ToolResult(False, "Another task took over the robot.")
        state = self._state["state"]
        if state in ACTIVE:
            if sent.question is None or now - sent.asked_at < self._answer_s:
                return None
            self._drop(sent)
            return ToolResult(False, f"{sent.trouble} Nobody answered, so I ended it.")
        return self._ended(sent, state)

    def _ended(self, sent: _Sent, state: str) -> ToolResult:
        steps = self._state.get("steps") or []
        data = {"state": state, "steps": steps}
        undone = [s for s in steps if s.get("state") != "done"]
        if state == "done" and steps and not undone:
            titles = ", ".join(str(s.get("title")) for s in steps)
            return ToolResult(True, f"Checked by the robot: {titles}.", data)
        if state == "done":
            titles = ", ".join(str(s.get("title")) for s in undone)
            text = f"Skipped: {titles or 'everything'}. {sent.trouble}".strip()
            return ToolResult(False, text, data)
        reason = str(self._state.get("reason") or "")
        text = reason if state == "failed" or not sent.trouble else sent.trouble
        return ToolResult(False, text or "The task ended early.", data)

    # -- helpers -----------------------------------------------------------
    def _fresh(self) -> bool:
        return self._clock() - self._state_at < LOST_S

    def _why_not(self) -> str:
        """Why the robot cannot take a plan now. Empty when it can."""
        if not self._fresh():
            return "The Autonomy manager is not running, so the robot did nothing."
        if self._held:
            return "Someone is in control of the robot, so it takes no plans from me."
        if self._state.get("stopped"):
            return "The emergency stop is on. A person must reset it first."
        if self._state["state"] in ACTIVE:
            return f'The robot is busy with "{self._state.get("mission")}".'
        return ""

    def _step_ids(self) -> set:
        return {s.get("id") for s in self._state.get("steps") or []}

    def _is_ours(self, sent: _Sent) -> bool:
        if sent.ids is not None:
            return self._step_ids() == sent.ids
        # The last run of the same saved plan may still be on show, already
        # "done". Only a run seen while it is active can be ours.
        return self._state.get("mission") == sent.name and (
            sent.started or self._state["state"] in ACTIVE
        )

    def _drop(self, sent: _Sent) -> None:
        if sent.ids is not None:
            self._dropped |= sent.ids
        if self._state.get("state") in ACTIVE and not self._is_ours(sent):
            return  # somebody else's task
        self._cancel()

    def _note_steps(self, sent: _Sent) -> None:
        for step in self._state.get("steps") or []:
            key, state = step.get("id"), step.get("state")
            if sent.states.get(key, "waiting") != state and state != "waiting":
                self._say(f"{step.get('title')}: {state}")
            sent.states[key] = state

    def _note_question(self, sent: _Sent) -> None:
        asked = self._state.get("question")
        if not isinstance(asked, dict):
            sent.question = None
            return
        text = str(asked.get("text") or "")
        options = tuple(str(option) for option in asked.get("options") or ())
        question = (asked.get("step"), text, options)
        if question == sent.question:
            return
        sent.question, sent.asked_at = question, self._clock()
        sent.trouble = text.replace(" What now?", "")
        self._ask(f"{text} Answer with: {', '.join(options)}.")
