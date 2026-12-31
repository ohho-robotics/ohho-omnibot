"""ScriptedBrain — offline natural-language goals without an LLM.

Understands ``go to the kitchen`` and ``fetch the cup`` (a plan stored on the
robot). Anything else is refused with a list of what it can do. Used on the
robot when ``ANTHROPIC_API_KEY`` is unset and in headless sim.
"""

from __future__ import annotations

import re
from typing import Callable, Collection, Optional, Sequence

from ..core.blackboard import WorldState
from ..core.types import Goal, Plan, ToolCall, ToolResult
from ..navigation.waypoints import SIM_NAMED_LOCATIONS

_POLITE = r"(?:please\s+)?(?:(?:can|could|would)\s+you\s+)?(?:please\s+)?"
_END = r"(?:\s+(?:please|now))*\s*[.!?]*"
_GO = r"(?:go|move|navigate|drive|head)\s+(?:to\s+)?(?:the\s+)?"
_DO = r"(?:run|start|do|fetch|get|bring|bring\s+me)\s+(?:the\s+)?"


def _match(verb: str, names: Collection[str], text: str) -> Optional[str]:
    """The name, when the whole sentence is the verb and that name.

    A name somewhere in a longer sentence is not enough: "fetch the cup from
    the kitchen" is not done by driving to the kitchen.
    """
    if not names:
        return None
    known = "|".join(re.escape(name) for name in names)
    found = re.fullmatch(
        rf"{_POLITE}{verb}({known})(?:\s+(?:task|plan))?{_END}",
        text.strip(),
        re.IGNORECASE,
    )
    return found.group(1).lower() if found else None


def parse_navigation_location(
    text: str, places: Collection[str] = tuple(SIM_NAMED_LOCATIONS)
) -> Optional[str]:
    """Return the place a "go to" sentence names, or ``None``."""
    return _match(_GO, places, text or "")


class ScriptedBrain:
    """Deterministic reasoner for a few typed or spoken goals."""

    def __init__(
        self,
        places: Collection[str] = tuple(SIM_NAMED_LOCATIONS),
        saved_plans: Callable[[], Collection[str]] = tuple,
    ) -> None:
        self.places = places
        self.saved_plans = saved_plans

    def plan(
        self,
        goal: Goal,
        world: WorldState,
        memory_context: str,
        history: Sequence[ToolResult],
    ) -> Plan:
        if history:
            last = history[-1]
            return Plan(
                rationale=last.output, goal_complete=last.ok, give_up=not last.ok
            )

        structured = goal.structured or {}
        place = structured.get("location") or structured.get("navigate")
        if isinstance(place, str):
            place = place.lower().strip()
        else:
            place = parse_navigation_location(goal.text, self.places)
        if place in self.places:
            return Plan(
                rationale=f"scripted: go to {place}",
                calls=[ToolCall("navigate_to", {"location": place})],
            )

        saved = {name.lower(): name for name in self.saved_plans()}
        name = _match(_DO, saved, goal.text)
        if name is not None:
            return Plan(
                rationale=f"scripted: run the saved plan {name}",
                calls=[ToolCall("run_saved_plan", {"name": saved[name]})],
            )
        known = [f"go to {place}" for place in sorted(self.places)]
        known += [f"run {name}" for name in sorted(saved)]
        return Plan(
            give_up=True,
            rationale=f'I do not understand "{goal.text}". I can: {", ".join(known)}.',
        )

    def reset(self) -> None:
        pass
