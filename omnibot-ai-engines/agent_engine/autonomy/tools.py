"""What Mind may ask of the robot.

Each action is a plan for the Autonomy manager. There is no tool for motor
commands or control modes, so no model can reach them.
"""

from __future__ import annotations

import time
from typing import Callable, Collection

from ..core.tools import ToolParam, ToolRegistry, ToolSpec
from ..core.types import ToolResult
from . import plans
from .link import AutonomyLink


def robot_tools(
    link: AutonomyLink,
    places: Collection[str],
    ask: Callable[[str], None],
    describe: Callable[[], str],
    folded: Callable[[], bool] = lambda: False,
) -> ToolRegistry:
    """``folded`` says whether the arm is in its driving pose already."""
    registry = ToolRegistry()

    def at(location, plan):
        name = str(location).lower().strip()
        if name not in places:
            known = ", ".join(sorted(places))
            return ToolResult(
                False, f'I do not know a place called "{name}". I know: {known}.'
            )
        return link.run(plan(name))

    def arm(task):
        if not str(task).strip():
            return ToolResult(False, "The arm task is empty.")
        return link.run(plans.arm_task(str(task)))

    def drive_then(location, task):
        if not str(task).strip():
            return ToolResult(False, "The arm task is empty.")
        return at(location, lambda n: plans.drive_then(n, str(task), folded()))

    def question(question):
        ask(question)
        return ToolResult(True, "asked the person")

    def cancel():
        stopped = link.stop()
        return ToolResult(True, "stopped" if stopped else "nothing was running")

    def wait(seconds=1.0):
        time.sleep(max(0.0, min(float(seconds), 5.0)))
        return ToolResult(True, "waited")

    location = ToolParam("location", f"one of: {', '.join(sorted(places))}")
    task = ToolParam("task", "what the arm should do, in a few words")
    for spec in (
        ToolSpec(
            "navigate_to",
            "Drive to a known place. Returns when the robot is there, or why not.",
            lambda location: at(location, lambda n: plans.drive_to(n, folded())),
            [location],
            acts=True,
        ),
        ToolSpec(
            "navigate_then_execute",
            "Drive to a known place, then do one arm task there.",
            drive_then,
            [location, task],
            acts=True,
        ),
        ToolSpec(
            "do_arm_task",
            "Do one arm task where the robot stands, with a learned policy.",
            arm,
            [task],
            acts=True,
        ),
        ToolSpec(
            "run_saved_plan",
            "Run a plan stored on the robot, by name.",
            lambda name: link.start_saved(str(name).strip()),
            [ToolParam("name", "the plan's name")],
            acts=True,
        ),
        ToolSpec("cancel_mission", "End the task I started.", cancel),
        ToolSpec(
            "ask_human",
            "Ask the person one short question and wait for the answer.",
            question,
            [ToolParam("question", "the question")],
        ),
        ToolSpec(
            "wait",
            "Pause briefly before looking at the world again.",
            wait,
            [ToolParam("seconds", "seconds (<=5)", required=False, type="number")],
        ),
        ToolSpec(
            "query_world_state",
            "Get a fresh summary of the world.",
            lambda: ToolResult(True, describe()),
        ),
    ):
        registry.register(spec)
    return registry
