# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Mind's loop against the real Autonomy manager, on a pretend robot.

Only the topics are missing: ``Bench`` carries the texts between the two sides
the way ``agent_node`` and ``autonomy_manager_node`` do.
"""

import copy
import json

import pytest
from agent_engine.autonomy import AutonomyLink, robot_tools
from agent_engine.core.blackboard import WorldState
from agent_engine.core.harness import AgentHarness
from agent_engine.core.types import GoalStatus, HarnessPhase, Plan, ToolCall
from agent_engine.reasoners.scripted_brain import ScriptedBrain
from omnibot_autonomy.manager import AutonomyManager, Outcome, Refused
from omnibot_autonomy.methods import Facts
from omnibot_autonomy.plan import PlanError, read_plan
from test_autonomy_manager import ALL, CUP, Robot

PLACES = {"kitchen": (2.0, 0.0, 0.0), "desk": (0.0, 1.5, 0.0)}


class Bench:
    def __init__(self, reasoner=None):
        self.now = 0.0
        self.alive = True  # the manager's node is up
        self.held = False
        self.asked, self.said, self.sent, self.outcomes = [], [], [], []
        self.robot = Robot()
        self.robot.facts_now = Facts(simulation=True, ready=ALL, distance_m=2.0)
        self.manager = AutonomyManager(self.robot, clock=lambda: self.now)
        self.link = AutonomyLink(
            send=self.command,
            cancel=self.cancel,
            ask=self.asked.append,
            say=self.said.append,
            clock=lambda: self.now,
        )
        self.mind = AgentHarness(
            self,
            reasoner or ScriptedBrain(PLACES, lambda: self.link.saved_plans),
            robot_tools(
                self.link,
                PLACES,
                self.asked.append,
                lambda: "",
                lambda: self.robot.carry,
            ),
            on_outcome=lambda goal, text: self.outcomes.append((goal.status, text)),
        )
        self.tick()

    def perceive(self):
        return WorldState()

    def command(self, text):
        self.sent.append(text)
        if not self.alive or self.held:
            return
        _, verb, *rest = text.split(maxsplit=2)
        try:
            if verb == "run":
                self.manager.start("plan", read_plan(rest[0], PLACES))
            elif verb == "start":
                self.manager.start(rest[0], read_plan(copy.deepcopy(CUP), PLACES))
            else:
                self.manager.command(text.split()[1:])
        except (Refused, PlanError) as exc:
            self.link.on_log(json.dumps({"kind": "refused", "text": f"Not done: {exc}"}))

    def cancel(self):
        if self.alive and self.manager.active:
            self.manager.end("Cancelled")

    def tick(self, times=1, seconds=0.5):
        for _ in range(times):
            self.now += seconds
            if self.alive:
                self.manager.tick()
                state = {**self.manager.snapshot(), "plans": ["cup"]}
                self.link.on_state(json.dumps(state))
                for entry in self.manager.log:
                    self.link.on_log(json.dumps(entry))
            self.mind.tick()

    def finish(self, part, ok=True, text="checked"):
        self.robot.running[part].outcome = Outcome(ok, text, False)
        self.tick(4)

    def ask_for(self, text):
        goal = self.mind.submit_goal(text)
        self.tick(12)
        return goal

    @property
    def running(self):
        return {part for part, lane in self.manager.lanes.items() if lane.step}


@pytest.fixture
def bench():
    return Bench()


def fold(bench):
    bench.robot.carry = True
    bench.finish("arm")


def test_mind_waits_for_the_drive_and_only_then_says_it_is_done(bench):
    goal = bench.ask_for("go to the kitchen")
    assert bench.running == {"arm"}  # the arm folds first
    fold(bench)
    assert bench.running == {"base"}
    bench.tick(100)
    assert goal.status is GoalStatus.ACTIVE
    assert bench.mind.phase is HarnessPhase.WAIT_RESULT
    assert not bench.outcomes
    bench.finish("base")
    bench.tick(4)
    assert goal.status is GoalStatus.SUCCEEDED
    assert bench.outcomes == [
        (GoalStatus.SUCCEEDED, "Checked by the robot: Fold the arm, Drive to kitchen.")
    ]


def test_an_arm_that_is_folded_already_is_not_folded_again(bench):
    bench.robot.carry = True
    bench.ask_for("go to the kitchen")
    assert bench.running == {"base"}


def failed_drive(bench):
    bench.robot.carry = True
    goal = bench.ask_for("go to the kitchen")
    while bench.running:
        bench.finish("base", ok=False, text="the way is blocked")
    bench.tick(2)
    return goal


def test_a_failed_drive_is_a_question_and_then_a_failure(bench):
    goal = failed_drive(bench)
    assert goal.status is GoalStatus.ACTIVE
    assert "the way is blocked" in bench.asked[-1]
    assert bench.link.answer("give up")
    bench.tick(6)
    assert goal.status is GoalStatus.FAILED
    assert "the way is blocked" in bench.outcomes[-1][1]


def test_an_answer_can_try_again_and_then_succeed(bench):
    goal = failed_drive(bench)
    assert bench.link.answer("Try again!")
    bench.tick(2)
    assert bench.running == {"base"}
    bench.finish("base")
    bench.tick(4)
    assert goal.status is GoalStatus.SUCCEEDED


def test_an_unclear_answer_is_asked_again_and_changes_nothing(bench):
    failed_drive(bench)
    sent = len(bench.sent)
    assert bench.link.answer("yes")  # "done" is not offered after a failure
    assert len(bench.sent) == sent
    assert "retry" in bench.asked[-1]


def test_a_skipped_step_is_not_a_success(bench):
    goal = failed_drive(bench)
    bench.link.answer("skip")
    bench.tick(6)
    assert bench.manager.state == "done"
    assert goal.status is GoalStatus.FAILED
    assert "Skipped: Drive to kitchen" in bench.outcomes[-1][1]


def test_a_question_nobody_answers_ends_the_task(bench):
    goal = failed_drive(bench)
    bench.tick(610)
    assert goal.status is GoalStatus.FAILED
    assert "Nobody answered" in bench.outcomes[-1][1]
    assert not bench.manager.active


def test_a_robot_with_no_proven_method_reports_why(bench):
    bench.robot.facts_now = Facts(simulation=False, ready=ALL, distance_m=2.0)
    goal = bench.ask_for("go to the kitchen")
    bench.tick(30)
    assert goal.status is not GoalStatus.SUCCEEDED
    assert not bench.robot.attempts
    assert "proof" in bench.asked[-1]


def test_no_manager_is_a_failure(bench):
    bench.alive = False
    bench.now += 10
    goal = bench.ask_for("go to the kitchen")
    assert goal.status is GoalStatus.FAILED
    assert "not running" in bench.outcomes[-1][1]
    assert not bench.sent


def test_losing_the_manager_during_the_task_is_a_failure(bench):
    goal = bench.ask_for("go to the kitchen")
    bench.alive = False
    bench.tick(20)
    assert goal.status is GoalStatus.FAILED
    assert "Lost contact" in bench.outcomes[-1][1]
    bench.alive = True
    bench.tick(2)
    assert not bench.manager.active  # given up on, so it may not go on


def test_a_person_in_control_is_told_why_nothing_happens(bench):
    bench.held = True
    bench.link.on_control('{"held": true}')
    goal = bench.ask_for("go to the kitchen")
    assert goal.status is GoalStatus.FAILED
    assert "in control" in bench.outcomes[-1][1]
    assert not bench.sent


def test_a_plan_the_manager_never_sees_is_a_failure(bench):
    bench.held = True  # Mind has not heard about it yet
    goal = bench.ask_for("go to the kitchen")
    assert goal.status is GoalStatus.ACTIVE
    bench.tick(24)
    assert goal.status is GoalStatus.FAILED


def test_the_managers_refusal_is_the_reason(bench):
    bench.robot.problem = "the arm is not reporting"
    goal = bench.ask_for("go to the kitchen")
    bench.tick(6)
    assert goal.status is GoalStatus.FAILED
    assert "the arm is not reporting" in bench.outcomes[-1][1]


def test_somebody_elses_task_is_neither_replaced_nor_ended(bench):
    bench.manager.start("cup", read_plan(copy.deepcopy(CUP), PLACES))
    bench.tick()
    goal = bench.ask_for("go to the kitchen")
    assert goal.status is GoalStatus.FAILED
    assert "busy" in bench.outcomes[-1][1]
    assert bench.manager.active


def test_ending_the_task_somewhere_else_is_a_failure(bench):
    goal = bench.ask_for("go to the kitchen")
    bench.manager.end()
    bench.tick(6)
    assert goal.status is GoalStatus.FAILED
    assert "A person ended it" in bench.outcomes[-1][1]


def test_an_emergency_stop_ends_the_task(bench):
    goal = bench.ask_for("go to the kitchen")
    bench.manager.on_stop(True)
    bench.mind.set_emergency_stop(True)
    bench.tick(6)
    assert goal.status is GoalStatus.CANCELLED
    assert not bench.manager.active


def test_a_saved_plan_that_finished_before_is_not_mistaken_for_this_one(bench):
    bench.manager.start("cup", read_plan(copy.deepcopy(CUP), PLACES))
    for step in bench.manager.steps:
        step.state = "done"
    bench.manager.state = "done"
    bench.tick()
    bench.held = True  # the new start never arrives
    goal = bench.ask_for("fetch the cup")
    assert bench.sent == ["autonomy start cup"]
    bench.tick(30)
    assert goal.status is GoalStatus.FAILED


def test_the_cup_plan_runs_by_name(bench):
    goal = bench.ask_for("run the cup plan")
    assert bench.manager.name == "cup" and bench.manager.active
    bench.manager.end()
    bench.tick(6)
    assert goal.status is GoalStatus.FAILED


class Brain:
    """Says whatever it is told to say, like a model that is wrong."""

    def __init__(self, *plans):
        self.plans = list(plans)

    def plan(self, *_args):
        return self.plans.pop(0) if len(self.plans) > 1 else self.plans[0]

    def reset(self):
        pass


def test_a_model_cannot_talk_a_failure_into_a_success():
    bench = Bench(
        Brain(
            Plan(calls=[ToolCall("navigate_to", {"location": "kitchen"})]),
            Plan(goal_complete=True, rationale="The robot is in the kitchen."),
        )
    )
    goal = failed_drive(bench)
    bench.link.answer("end")
    bench.tick(6)
    assert goal.status is GoalStatus.FAILED


def test_what_nobody_can_check_needs_a_persons_yes():
    call = ToolCall("do_arm_task", {"task": "wave"})
    bench = Bench(Brain(Plan(calls=[call]), Plan(goal_complete=True)))
    goal = bench.ask_for("wave")
    bench.finish("arm", ok=None, text="the policy stopped")
    assert goal.status is GoalStatus.ACTIVE
    assert bench.link.answer("Yes, it worked.")
    bench.tick(6)
    assert goal.status is GoalStatus.SUCCEEDED


def test_drive_then_task_does_both_in_order():
    call = ToolCall("navigate_then_execute", {"location": "desk", "task": "wave"})
    bench = Bench(Brain(Plan(calls=[call]), Plan(goal_complete=True)))
    bench.robot.carry = True
    goal = bench.ask_for("wave at the desk")
    assert bench.running == {"base"}
    bench.finish("base")
    assert bench.running == {"arm"}
    bench.finish("arm")
    bench.tick(4)
    assert goal.status is GoalStatus.SUCCEEDED
