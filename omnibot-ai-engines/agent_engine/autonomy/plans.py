"""Build ``ohho.taskgraph/v1`` plans for the Autonomy manager.

Every plan gets its own step ids. The manager repeats them in its state, so a
result can never be mistaken for the result of another plan.
"""

from __future__ import annotations

import uuid
from typing import Any, Dict, List

SCHEMA = "ohho.taskgraph/v1"
MAX_TEXT = 500


def _step(
    step_id: str, backend: str, params: Dict[str, Any], check: str, after: List[str]
) -> Dict[str, Any]:
    return {
        "id": step_id,
        "depends_on": after,
        "backend": backend,
        "params": params,
        "preconditions": [],
        "success_check": check,
    }


def _plan(steps: List[Dict[str, Any]], reason: str) -> Dict[str, Any]:
    return {
        "schema": SCHEMA,
        "subtasks": steps,
        "router": {"reason": reason[:MAX_TEXT], "confidence": 1.0},
        "source": "llm",
    }


def _drive_steps(prefix: str, place: str, folded: bool) -> List[Dict[str, Any]]:
    steps = []
    if not folded:
        # The base may only drive while the arm is folded.
        steps.append(
            _step(
                f"{prefix}-fold",
                "moveit_arm",
                {"title": "Fold the arm", "action": "pose", "pose": "carry"},
                "The measured joints are in the carry pose.",
                [],
            )
        )
    steps.append(
        _step(
            f"{prefix}-drive",
            "nav2",
            # The manager looks the name up, so Mind never sends coordinates.
            {"title": f"Drive to {place}", "waypoint": place},
            f"The robot stands at {place}.",
            [step["id"] for step in steps],
        )
    )
    return steps


def _arm_step(prefix: str, task: str, after: List[str]) -> Dict[str, Any]:
    text = task.strip()[:MAX_TEXT]
    return _step(
        f"{prefix}-arm",
        "vla",
        {"title": text, "action": "task", "task": text},
        "A person confirms it, because nothing on the robot can check it yet.",
        after,
    )


def _prefix() -> str:
    return f"mind-{uuid.uuid4().hex[:8]}"


def drive_to(place: str, folded: bool = False) -> Dict[str, Any]:
    """Fold the arm unless it already is, then drive to a named place."""
    return _plan(_drive_steps(_prefix(), place, folded), f"Drive to {place}.")


def arm_task(task: str) -> Dict[str, Any]:
    """Do one task with the arm, where the robot stands."""
    return _plan([_arm_step(_prefix(), task, [])], task.strip())


def drive_then(place: str, task: str, folded: bool = False) -> Dict[str, Any]:
    """Drive to a named place, then do one task with the arm there."""
    prefix = _prefix()
    steps = _drive_steps(prefix, place, folded)
    steps.append(_arm_step(prefix, task, [steps[-1]["id"]]))
    return _plan(steps, f"Drive to {place}, then: {task.strip()}")
