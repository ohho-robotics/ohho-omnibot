"""Runs a task plan on the base and the arm. No ROS imports.

``autonomy_manager_node`` wraps this and calls ``tick`` many times a second.
The robot is reached only through ``robot``, which offers:

``facts(step)``                 a ``methods.Facts`` for choosing a method
``start(step, method)``         an attempt with ``poll()`` and ``cancel()``.
                                ``poll`` returns None while it runs, then an
                                ``Outcome``
``hold(part)``                  stop the part where it is and refuse every source
``hand_over(part)``             let a person drive the part
``in_carry()``                  True when the arm is folded for driving
``not_ready()``                 why nothing may start, or an empty string

Rules
-----
- Base and arm run at the same time only while the arm is in a carry pose.
  Otherwise the base waits for the arm. The muxes enforce this as well.
- A step is done only when its success check says so. If nothing can check it,
  a person is asked.
- When a method fails, the part holds and the next method is tried. When none
  is left, a person is asked. Nothing else starts meanwhile.
- After an emergency stop the mission is paused. Resetting the stop does not
  resume it.
"""

import time
from dataclasses import dataclass

from omnibot_autonomy.methods import BY_KEY, rank
from omnibot_autonomy.plan import ARM, BASE, PARTS

PICKS = ("auto", "ask", "choose")
LINK_RULES = ("finish", "stop", "carry_on")
FAILURE_RULES = ("ask", "end")
WAITING, RUNNING, DONE, SKIPPED = "waiting", "running", "done", "skipped"
FINISHED = (DONE, SKIPPED)
ACTIVE_STATES = ("running", "paused")
LOG_LIMIT = 300
# How long the mission may stand still before it asks a person.
BLOCKED_S = 10.0


@dataclass(frozen=True)
class Outcome:
    """How an attempt ended.

    ``ok`` None means it finished but nothing could check the result.
    ``fatal`` means another method cannot help, for example a dropped cup.
    """

    ok: bool | None
    text: str
    fatal: bool = False


class Lane:
    """What one part is doing."""

    def __init__(self):
        self.step = None
        self.method = None
        self.why = ""
        self.attempt = None
        self.started = 0.0
        self.owner = "mission"
        self.pick = "auto"
        self.chosen = None  # method a person named for the next start


class Refused(ValueError):
    """A command that cannot be done now. The text is shown to the person."""


class AutonomyManager:
    def __init__(self, robot, clock=time.monotonic, on_log=None):
        self._robot = robot
        self._clock = clock
        self._on_log = on_log
        self.lanes = {part: Lane() for part in PARTS}
        self.steps = []
        self.name = ""
        self.state = "idle"
        self.reason = ""
        self.question = None
        self.link_rule = "finish"
        self.failure_rule = "ask"
        self.log = []
        self._stopped = False
        self._person = False
        self._pause_when_quiet = ""
        self._blocked_since = None
        self._other = None  # a running wait or ask step
        self._other_until = 0.0

    # ── Commands ──────────────────────────────────────────────────────────────

    @property
    def active(self):
        return self.state in ACTIVE_STATES

    def start(self, name, steps):
        if self._stopped:
            raise Refused("the emergency stop is on. Reset it first")
        if self.active:
            raise Refused(f'"{self.name}" is still running. End it first')
        if not steps:
            raise Refused("the plan has no steps")
        self._need_robot()
        self.name, self.steps = name, list(steps)
        self.state, self.reason, self.question = "running", "", None
        self._pause_when_quiet = ""
        self._blocked_since = self._other = None
        for part, lane in self.lanes.items():
            lane.step = lane.method = lane.attempt = lane.chosen = None
            lane.why, lane.owner = "", "mission"
            self._robot.hold(part)
        self._note("mission", f'Started "{name}"')

    def command(self, words):
        """Apply one command, given as a list of words. Raises ``Refused``."""
        verb, rest = (words[0], words[1:]) if words else ("", [])
        simple = {
            "pause": self.pause,
            "resume": self.resume,
            "skip": self.skip,
            "retry": self.retry,
            "done": self.confirm_done,
            "end": self.end,
        }
        if verb in simple and not rest:
            return simple[verb]()
        if verb in ("take", "give") and len(rest) == 1 and rest[0] in PARTS:
            return (self.take if verb == "take" else self.give)(rest[0])
        if verb == "use" and len(rest) == 2 and rest[0] in PARTS:
            return self.use(*rest)
        if verb == "pick" and len(rest) == 2 and rest[0] in PARTS and rest[1] in PICKS:
            self.lanes[rest[0]].pick = rest[1]
            return self._note("setting", f"{rest[1]} picks the {rest[0]} method")
        if verb == "link" and len(rest) == 1 and rest[0] in LINK_RULES:
            self.link_rule = rest[0]
            return self._note("setting", f"if the link drops: {rest[0]}")
        if verb == "failure" and len(rest) == 1 and rest[0] in FAILURE_RULES:
            self.failure_rule = rest[0]
            return self._note("setting", f"if every method fails: {rest[0]}")
        raise Refused(f'unknown command "{" ".join(words)}"')

    def pause(self, reason="A person paused it"):
        self._need_mission()
        if self.state == "paused":
            return
        for part in PARTS:
            self._drop(part)
        self.state, self.reason = "paused", reason
        self._pause_when_quiet = ""
        self._note("mission", f"Paused. {reason}")

    def resume(self):
        self._need_mission()
        if self._stopped:
            raise Refused("the emergency stop is on. Reset it first")
        if self.question is not None:
            raise Refused(f"answer this first: {self.question['text']}")
        self._need_robot()
        if self.state == "paused":
            for part, lane in self.lanes.items():
                if lane.owner == "mission":
                    # A stop put the muxes back in hand driving.
                    self._robot.hold(part)
            self.state, self.reason = "running", ""
            self._note("mission", "Resumed")

    def end(self, reason="A person ended it"):
        self._need_mission()
        for part in PARTS:
            self._drop(part)
        self._finish("ended", reason)

    def skip(self):
        """Skip the step in question, else every running step that is not a keep."""
        self._need_mission()
        if self.question is not None:
            steps = [self._step(self.question["step"])]
        else:
            steps = [
                lane.step
                for lane in self.lanes.values()
                if lane.step is not None and lane.step.action != "keep"
            ]
            steps += [self._other] if self._other is not None else []
        if not steps:
            raise Refused("no step is running")
        for step in steps:
            self._close(step, SKIPPED, "A person skipped it")

    def retry(self):
        step = self._asked("retry")
        step.tried.clear()
        step.failure = ""
        self._blocked_since = self.question = None
        self._note("choice", "Trying it again", step=step)

    def confirm_done(self):
        """A person says the step in question, or in their hands, is done."""
        if self.question is not None:
            return self._close(self._asked("done"), DONE, "A person says it is done")
        self._need_mission()
        ready = [
            step
            for step in self.steps
            if step.part is not None
            and self.lanes[step.part].owner == "person"
            and step.state == WAITING
            and self._unblocked(step)
        ]
        if not ready:
            raise Refused("there is no step to mark as done")
        self._close(ready[0], DONE, "A person did it by hand")

    def use(self, part, key):
        """Do the current step of ``part`` with this method."""
        self._need_mission()
        method, lane = BY_KEY.get(key), self.lanes[part]
        if method is None or method.part != part:
            raise Refused(f'the {part} has no method "{key}"')
        step = lane.step or next(
            (s for s in self.steps if s.part == part and s.state not in FINISHED), None
        )
        if step is None:
            raise Refused(f"the {part} has no step left")
        verdict = next(
            v for v in rank(step, self._robot.facts(step)) if v.method is method
        )
        if not verdict.ok:
            raise Refused(verdict.reason)
        if lane.step is not None:
            self._drop(part)
        lane.chosen = key
        if key in step.tried:
            step.tried.remove(key)
        if self.question is not None and self.question["step"] == step.id:
            self.question = None
        self._note("choice", f"A person chose {method.name}", part, step)

    def take(self, part):
        """A person drives this part. The other one carries on."""
        self._need_mission()
        if self._stopped:
            raise Refused("the emergency stop is on. Reset it first")
        lane = self.lanes[part]
        if lane.owner == "person":
            return
        self._drop(part)
        lane.owner = "person"
        if self.question is not None and self._step(self.question["step"]).part == part:
            self.question = None
        self._robot.hand_over(part)
        self._note("control", f"A person took over the {part}", part)

    def give(self, part):
        self._need_mission()
        lane = self.lanes[part]
        if lane.owner == "mission":
            return
        lane.owner = "mission"
        self._robot.hold(part)
        self._note("control", f"The {part} is back with the mission", part)

    # ── Things that happen to the robot ───────────────────────────────────────

    def on_stop(self, latched):
        """The emergency stop. Releasing it never resumes anything."""
        was, self._stopped = self._stopped, bool(latched)
        if not self._stopped or was or not self.active:
            return
        for part, lane in self.lanes.items():
            self._drop(part)
            # The muxes went back to hand driving, which is locked too.
            lane.owner = "mission"
        self.state, self.reason = "paused", "Emergency stop"
        self._pause_when_quiet = ""
        self._note("stop", "Emergency stop. The mission is paused")

    def on_person(self, held):
        """Whether someone is in control. Losing them counts as a lost link."""
        was, self._person = self._person, bool(held)
        if self._person:
            self._pause_when_quiet = ""
            return
        if not was or self.state != "running" or self.link_rule == "carry_on":
            return
        reason = "The person in control left"
        # A person's hands leave with them.
        for part, lane in self.lanes.items():
            if lane.owner == "person":
                lane.owner = "mission"
                self._robot.hold(part)
        if self.link_rule == "stop":
            self.pause(reason)
        else:
            self._pause_when_quiet = reason
            self._note("link", f"{reason}. Finishing this step, then holding")

    # ── The loop ──────────────────────────────────────────────────────────────

    def tick(self):
        if self.state != "running" or self._stopped:
            return
        reason = self._robot.not_ready()
        if reason:
            return self.pause(reason.capitalize())
        for part in PARTS:
            self._poll(part)
            if self.state != "running":
                return
        self._poll_other()
        if self._pause_when_quiet and not self._moving():
            return self.pause(self._pause_when_quiet)
        if all(step.state in FINISHED for step in self.steps):
            return self._finish("done", "Every step is done")
        if self.question is not None or self._pause_when_quiet:
            return
        blocked = None
        for step in self.steps:
            if step.state == WAITING and self._unblocked(step):
                step.text = self._waits_for(step)
                if not step.text:
                    self._try_start(step)
                elif blocked is None:
                    blocked = step
            if self.question is not None or self.state != "running":
                return
        self._watch_blocked(blocked)

    def _watch_blocked(self, step):
        """Ask instead of standing still for ever."""
        busy = self._other is not None or any(
            lane.owner == "person" or (lane.step and lane.step.action != "keep")
            for lane in self.lanes.values()
        )
        if step is None or busy:
            self._blocked_since = None
        elif self._blocked_since is None:
            self._blocked_since = self._clock()
        elif self._clock() - self._blocked_since > BLOCKED_S:
            self._blocked_since = None
            self._ask(
                step,
                f"{step.title} cannot start: {step.text}. What now?",
                ["retry", f"take {ARM}", "skip", "end"],
            )

    def _moving(self):
        """Steps still under way. A keep that has nothing left to wait for is not."""
        lanes = [lane.step for lane in self.lanes.values() if lane.step is not None]
        return any(
            step.action != "keep"
            or any(self._step(other).state == RUNNING for other in step.while_steps)
            for step in lanes
        )

    def _poll(self, part):
        lane = self.lanes[part]
        step, method = lane.step, lane.method
        if step is None:
            return
        if step.action == "keep" and self._kept_long_enough(step):
            return self._close(step, DONE, "Held for the whole drive")
        outcome = lane.attempt.poll()
        limit = step.timeout_s or method.timeout_s
        if (
            outcome is None
            and step.action != "keep"
            and self._clock() - lane.started > limit
        ):
            outcome = Outcome(False, f"no result after {limit:.0f} s")
        if outcome is None:
            return
        if outcome.ok:
            return self._close(step, DONE, outcome.text)
        self._drop(part)
        if outcome.ok is None:
            return self._ask(
                step, f"{outcome.text}. Did it work?", ["done", "retry", "skip", "end"]
            )
        step.tried.append(method.key)
        step.failure = f"{method.name}: {outcome.text}"
        self._note("failed", f"{method.name}: {outcome.text}", part, step, method)
        if step.action == "keep":
            # The base must not drive on with an arm that is not held.
            self._drop(BASE)
        if outcome.fatal:
            step.tried.extend(k for k in BY_KEY if k not in step.tried)
            self._out_of_methods(step, outcome.text)

    def _kept_long_enough(self, step):
        return all(self._step(other).state in FINISHED for other in step.while_steps)

    def _poll_other(self):
        step = self._other
        if step is None or self._clock() < self._other_until:
            return
        if step.action == "wait":
            self._close(step, DONE, "Waited")

    def _unblocked(self, step):
        return all(self._step(other).state in FINISHED for other in step.depends_on)

    def _try_start(self, step):
        if step.part is None:
            return self._start_other(step)
        lane = self.lanes[step.part]
        if step.action == "keep" and self._kept_long_enough(step):
            return self._close(step, DONE, "Nothing left to hold for")
        ranked = rank(step, self._robot.facts(step))
        usable = [v for v in ranked if v.ok and v.method.key not in step.tried]
        chosen = next((v for v in usable if v.method.key == lane.chosen), None)
        if chosen is None and lane.chosen is not None:
            lane.chosen = None
        if not usable:
            reasons = [
                v.reason
                for v in ranked
                if not v.ok
                and step.action in v.method.actions
                and (not step.methods or v.method.key in step.methods)
            ]
            if step.failure:
                reasons.insert(0, step.failure)
            return self._out_of_methods(step, "; ".join(reasons))
        if chosen is None:
            if lane.pick != "auto":
                return self._ask_method(step, usable, lane.pick)
            chosen = usable[0]
            why = chosen.reason
            if step.tried:
                failed = BY_KEY[step.tried[-1]].name
                why = f"{failed} failed, next in the list"
        else:
            why = "chosen by a person"
        lane.chosen = None
        lane.step, lane.method, lane.why = step, chosen.method, why
        lane.started = self._clock()
        step.state, step.text = RUNNING, ""
        lane.attempt = self._robot.start(step, chosen.method)
        self._note("choice", why, step.part, step, chosen.method)

    def _waits_for(self, step):
        """Why a step cannot start yet. Empty when it can.

        Base and arm run together only while the arm is in a carry pose.
        """
        if step.part is None:
            return "" if self._other is None else "another step is waiting"
        lane = self.lanes[step.part]
        if lane.owner != "mission":
            return "a person has this part"
        if lane.step is not None:
            return f"the {step.part} is busy"
        arm, base = self.lanes[ARM].step, self.lanes[BASE].step
        if step.part == ARM:
            # Leaving the carry pose needs the base to stand still.
            if base is None or step.action == "keep":
                return ""
            return "the base is still driving"
        holders = [
            s
            for s in self.steps
            if step.id in s.while_steps and s.state not in FINISHED
        ]
        if any(arm is not holder for holder in holders):
            return "the arm must hold first"
        if arm is not None and arm.action != "keep":
            return "the arm is still working"
        return "" if self._robot.in_carry() else "the arm is not folded for driving"

    def _start_other(self, step):
        if self._other is not None:
            return
        self._other, step.state = step, RUNNING
        if step.action == "wait":
            self._other_until = self._clock() + float(step.params["seconds"])
        else:
            text = step.params.get("text") or step.title
            self._ask(step, str(text), ["done", "skip", "end"])

    # ── Endings and questions ─────────────────────────────────────────────────

    def _drop(self, part):
        """Stop the running attempt and hold. Its step can start again."""
        lane = self.lanes[part]
        attempt, step = lane.attempt, lane.step
        lane.attempt = lane.step = lane.method = None
        lane.why = ""
        if attempt is not None:
            attempt.cancel()
            step.state = WAITING
        if lane.owner == "mission":
            self._robot.hold(part)

    def _close(self, step, state, text):
        if step.part is not None and self.lanes[step.part].step is step:
            method = self.lanes[step.part].method
            self._drop(step.part)
        else:
            method = None
        if self._other is step:
            self._other = None
        if self.question is not None and self.question["step"] == step.id:
            self.question = None
        step.state, step.text = state, text
        self._note(state, text, step.part, step, method)

    def _out_of_methods(self, step, reason):
        if self.failure_rule == "end":
            for part in PARTS:
                self._drop(part)
            return self._finish("failed", f"{step.title}: {reason}")
        options = ["retry", "skip", "end"]
        if step.part is not None:
            options.insert(1, f"take {step.part}")
        self._ask(step, f"{step.title}: {reason}. What now?", options)

    def _ask_method(self, step, usable, pick):
        text = f"Which method for {step.title}?"
        if pick == "ask":
            text = f"Use {usable[0].method.name} for {step.title}?"
        self._ask(
            step, text, [f"use {step.part} {v.method.key}" for v in usable] + ["skip"]
        )

    def _ask(self, step, text, options):
        self.question = {"step": step.id, "text": text, "options": options}
        self._note("question", text, step.part, step)

    def _asked(self, answer):
        self._need_mission()
        if self.question is None or answer not in self.question["options"]:
            raise Refused(f'there is no question to answer with "{answer}"')
        return self._step(self.question["step"])

    def _finish(self, state, reason):
        self.state, self.reason, self.question = state, reason, None
        self._other, self._pause_when_quiet = None, ""
        for part, lane in self.lanes.items():
            lane.owner = "mission"
            self._robot.hold(part)
        self._note("mission", f"{state.capitalize()}. {reason}")

    def _need_robot(self):
        reason = self._robot.not_ready()
        if reason:
            raise Refused(reason)

    def _need_mission(self):
        if not self.active:
            raise Refused("no mission is running")

    def _step(self, step_id):
        return next(step for step in self.steps if step.id == step_id)

    # ── Reporting ─────────────────────────────────────────────────────────────

    def _note(self, kind, text, part=None, step=None, method=None):
        entry = {
            "time": round(time.time(), 3),
            "kind": kind,
            "part": part,
            "step": step.id if step is not None else None,
            "method": method.key if method is not None else None,
            "text": text,
        }
        self.log.append(entry)
        del self.log[:-LOG_LIMIT]
        if self._on_log is not None:
            self._on_log(entry)

    def snapshot(self):
        """The state as plain data, for ``/ohho/autonomy/state``."""
        lanes = {}
        for part, lane in self.lanes.items():
            lanes[part] = {
                "step": lane.step.id if lane.step else None,
                "method": lane.method.key if lane.method else None,
                "method_name": lane.method.name if lane.method else None,
                "why": lane.why,
                "owner": lane.owner,
                "pick": lane.pick,
                "max_ms": lane.method.max_ms if lane.method else None,
            }
        return {
            "schema": "ohho.autonomy/v1",
            "mission": self.name,
            "state": self.state,
            "reason": self.reason,
            "stopped": self._stopped,
            "link_rule": self.link_rule,
            "failure_rule": self.failure_rule,
            "question": self.question,
            "lanes": lanes,
            "steps": [
                {
                    "id": step.id,
                    "title": step.title,
                    "part": step.part,
                    "action": step.action,
                    "state": step.state,
                    "text": step.text,
                    "tried": list(step.tried),
                    "check": step.success_check,
                }
                for step in self.steps
            ],
        }
