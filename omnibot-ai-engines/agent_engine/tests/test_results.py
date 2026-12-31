"""The loop waits for results, and only confirmed results make a success."""

import unittest

from agent_engine.core.blackboard import WorldState
from agent_engine.core.harness import AgentHarness
from agent_engine.core.tools import ToolRegistry, ToolSpec
from agent_engine.core.types import (
    GoalStatus,
    HarnessPhase,
    Pending,
    Plan,
    Reflection,
    ToolCall,
    ToolResult,
)
from agent_engine.reasoners.scripted_brain import ScriptedBrain

GO = ToolCall("go", {})
LOOK = ToolCall("look", {})
FINISHED = Plan(goal_complete=True, rationale="all good")


class Bench:
    def __init__(self, *plans, **ports):
        self.plans, self.results, self.started = list(plans), [], 0
        self.outcomes = []
        tools = ToolRegistry()
        tools.register(ToolSpec("go", "", self._go, acts=True))
        tools.register(ToolSpec("look", "", lambda: ToolResult(True, "seen")))
        self.loop = AgentHarness(
            self,
            self,
            tools,
            on_outcome=lambda goal, text: self.outcomes.append((goal.status, text)),
            **ports,
        )
        self.goal = self.loop.submit_goal("anything")

    def _go(self):
        self.started += 1
        return Pending(lambda: self.results.pop(0) if self.results else None)

    def perceive(self):
        return WorldState()

    def plan(self, *_args):
        return self.plans.pop(0) if len(self.plans) > 1 else self.plans[0]

    def reset(self):
        pass

    def tick(self, times=30):
        for _ in range(times):
            self.loop.tick()


class TestResults(unittest.TestCase):
    def test_started_is_not_done(self):
        bench = Bench(Plan(calls=[GO]), FINISHED)
        bench.tick(100)
        self.assertIs(bench.loop.phase, HarnessPhase.WAIT_RESULT)
        self.assertEqual((bench.started, bench.outcomes), (1, []))
        bench.results.append(ToolResult(True, "there"))
        bench.tick()
        self.assertEqual(bench.outcomes, [(GoalStatus.SUCCEEDED, "there")])

    def test_a_failure_stays_a_failure_when_the_reasoner_disagrees(self):
        bench = Bench(Plan(calls=[GO]), FINISHED)
        bench.results.append(ToolResult(False, "blocked"))
        bench.tick()
        self.assertEqual(bench.outcomes, [(GoalStatus.FAILED, "blocked")])

    def test_the_same_action_done_again_clears_its_failure(self):
        bench = Bench(Plan(calls=[GO]), Plan(calls=[GO]), FINISHED)
        bench.results += [ToolResult(False, "blocked"), ToolResult(True, "there")]
        bench.tick()
        self.assertEqual(bench.outcomes, [(GoalStatus.SUCCEEDED, "there")])

    def test_a_goal_without_any_action_is_not_a_success(self):
        for first in (FINISHED, Plan(calls=[LOOK])):
            bench = Bench(first, FINISHED)
            bench.tick()
            self.assertEqual(bench.outcomes, [(GoalStatus.UNCONFIRMED, "all good")])

    def test_running_out_of_steps_is_a_failure(self):
        bench = Bench(Plan(calls=[LOOK]), max_steps_per_goal=3)
        bench.tick(60)
        self.assertEqual(bench.goal.status, GoalStatus.FAILED)

    def test_calls_after_a_failed_one_do_not_run(self):
        bench = Bench(Plan(calls=[GO, GO]), FINISHED)
        bench.results += [ToolResult(False, "blocked"), ToolResult(True, "there")]
        bench.tick()
        self.assertEqual(bench.started, 1)

    def test_calls_of_one_plan_wait_for_each_other(self):
        bench = Bench(Plan(calls=[GO, GO]), FINISHED)
        bench.tick()
        self.assertEqual(bench.started, 1)
        bench.results.append(ToolResult(True, "one"))
        bench.tick(1)
        self.assertEqual(bench.started, 2)

    def test_a_plan_without_calls_does_not_repeat_the_last_action(self):
        bench = Bench(Plan(calls=[GO]), Plan(), max_steps_per_goal=5)
        bench.results.append(ToolResult(True, "there"))
        bench.tick(60)
        self.assertEqual(bench.started, 1)
        self.assertEqual(bench.goal.status, GoalStatus.FAILED)

    def test_the_reflector_can_doubt_a_success_but_not_make_one(self):
        class Reflector:
            def __init__(self, says):
                self.says, self.saw = says, None

            def reflect(self, goal, _world, _history):
                self.saw = goal.status
                return Reflection(self.says, 0.9, "my view")

        for ok, says, end in (
            (False, True, GoalStatus.FAILED),
            (True, False, GoalStatus.FAILED),
            (True, True, GoalStatus.SUCCEEDED),
        ):
            reflector = Reflector(says)
            bench = Bench(Plan(calls=[GO]), FINISHED, reflector=reflector)
            bench.results.append(ToolResult(ok, "result"))
            bench.tick()
            self.assertEqual(bench.goal.status, end)
            self.assertEqual(reflector.saw is GoalStatus.SUCCEEDED, ok)

    def test_stopping_drops_the_goal_and_everything_behind_it(self):
        bench = Bench(Plan(calls=[GO]))
        behind = bench.loop.submit_goal("next")
        bench.tick(10)
        bench.loop.request_cancel("you asked me to stop")
        self.assertEqual(behind.status, GoalStatus.CANCELLED)
        bench.tick(5)
        self.assertEqual(bench.goal.status, GoalStatus.CANCELLED)
        self.assertIs(bench.loop.phase, HarnessPhase.IDLE)
        bench.loop.submit_goal("a new one")
        bench.tick(10)
        self.assertEqual(bench.started, 2)

    def test_an_old_reply_does_not_answer_a_new_question(self):
        bench = Bench(Plan(ask_human="Which cup?"))
        bench.loop.provide_human_response("yes")
        bench.tick()
        self.assertIs(bench.loop.phase, HarnessPhase.WAIT_HUMAN)


class TestPhrases(unittest.TestCase):
    """What the offline brain makes of a sentence. Add to it with every step."""

    PLACES = ("kitchen", "desk")
    CASES = (
        ("go to the kitchen", ("navigate_to", {"location": "kitchen"})),
        ("Please go to the kitchen.", ("navigate_to", {"location": "kitchen"})),
        ("Can you drive to the desk now?", ("navigate_to", {"location": "desk"})),
        ("head to kitchen please", ("navigate_to", {"location": "kitchen"})),
        ("fetch the cup", ("run_saved_plan", {"name": "cup"})),
        ("run the cup task", ("run_saved_plan", {"name": "cup"})),
        ("bring me the cup", ("run_saved_plan", {"name": "cup"})),
        # Doing half of these would be reported as done, so it does nothing.
        ("go to the kitchen and pick up the cup", None),
        ("fetch the cup from the kitchen", None),
        ("do not go to the kitchen", None),
        ("is the kitchen clean?", None),
        ("go to the garage", None),
        ("", None),
    )

    def test_phrases(self):
        brain = ScriptedBrain(self.PLACES, lambda: ["cup"])
        for text, want in self.CASES:
            with self.subTest(text):
                goal = AgentHarness(None, None, ToolRegistry()).submit_goal(text)
                plan = brain.plan(goal, WorldState(), "", ())
                got = [(call.tool, call.args) for call in plan.calls]
                self.assertEqual(got, [want] if want else [])
                self.assertEqual(plan.give_up, want is None)
                if want is None:
                    self.assertIn("go to kitchen", plan.rationale)


if __name__ == "__main__":
    unittest.main()
