"""Read a task plan into steps for the base and the arm. No ROS imports.

Plans use the existing ``ohho.taskgraph/v1`` format, checked by the same
validator as the simulator mission runner. Its ``backend`` names one method.
Here it only says which part a step is for, and which method to try first.

Extra ``params`` the manager reads:

==============  =============================================================
``title``       short text for people
``methods``     methods to try, best first. Others are not used.
``action``      arm steps: ``pose``, ``keep``, ``pick``, ``place`` or ``task``
``pose``        ``pose`` and ``keep``: a named arm pose
``while``       ``keep``: ids of the steps it lasts for
``object``      ``pick``, ``place``: ``name``, ``width``, ``height`` and map
                ``x``, ``y``. For ``place`` the position is where it goes.
``surface``     what it stands on: map ``x``, ``y``, ``yaw``, ``top`` height,
                ``size_x``, ``size_y``
``line_up``     base steps: map ``x``, ``y`` of the thing to end up in front
                of, and ``ahead``, the distance in metres. ``track`` true
                uses the tracked object when there is one.
``back_off``    base steps: metres to reverse first, away from a table
``timeout_s``   replaces the method's own time limit
==============  =============================================================
"""

import json
import math
from dataclasses import dataclass, field

from omnibot_lerobot.sim_mission_runner import (
    MissionGraphError,
    NavGoalError,
    load_graph,
    resolve_nav_goal,
    validate_graph,
)

BASE, ARM = "base", "arm"
PARTS = (BASE, ARM)

# backend -> (part, method tried first)
BACKEND_PARTS = {
    "nav2": (BASE, "nav2"),
    "native_nav": (BASE, "nav2"),
    "rl_nav": (BASE, "rl_nav"),
    "moveit_arm": (ARM, "moveit"),
    "vla": (ARM, "policy"),
    "wait": (None, None),
    "ask_human": (None, None),
}
ARM_ACTIONS = ("pose", "keep", "pick", "place", "task")
MAX_WAIT_S = 600.0
MAX_SURFACE_M = 5.0


class PlanError(ValueError):
    """The plan cannot be run. The text is shown to the person."""


@dataclass
class Step:
    id: str
    part: str | None
    action: str
    title: str
    first_method: str | None
    depends_on: tuple
    params: dict
    success_check: str
    methods: tuple = ()
    while_steps: tuple = ()
    goal: object = None
    timeout_s: float | None = None
    # Filled in while the mission runs.
    state: str = "waiting"
    text: str = ""
    tried: list = field(default_factory=list)
    failure: str = ""  # the last method that failed, and why


def _number(value, label):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise PlanError(f"{label} must be a number")
    if not math.isfinite(value):
        raise PlanError(f"{label} must be a finite number")
    return float(value)


def _strings(value, label):
    if not isinstance(value, list) or not all(isinstance(item, str) for item in value):
        raise PlanError(f"{label} must be a list of names")
    return tuple(value)


def _require(params, key, fields, label):
    group = params.get(key)
    if not isinstance(group, dict):
        raise PlanError(f"{label} needs {key}")
    for name in fields:
        _number(group.get(name), f"{label} {key}.{name}")


def _surface(params, label):
    _require(params, "surface", ("x", "y", "yaw", "top", "size_x", "size_y"), label)
    for name in ("size_x", "size_y"):
        if not 0.0 < params["surface"][name] <= MAX_SURFACE_M:
            raise PlanError(
                f"{label} surface.{name} must be above 0 and up to {MAX_SURFACE_M:.0f} m"
            )


def _arm_action(task, backend):
    params, label = task["params"], f'step "{task["id"]}"'
    action = params.get("action", "task" if backend == "vla" else None)
    if action not in ARM_ACTIONS:
        raise PlanError(f"{label} needs an action: {', '.join(ARM_ACTIONS)}")
    if action in ("pose", "keep") and not isinstance(params.get("pose"), str):
        raise PlanError(f"{label} needs the name of a pose")
    if action in ("pick", "place"):
        _require(params, "object", ("width", "height", "x", "y"), label)
        _surface(params, label)
    if action == "keep" and not params.get("while"):
        raise PlanError(f"{label} needs the steps it lasts for in while")
    if action == "task" and not str(params.get("task", "")).strip():
        raise PlanError(f"{label} needs a task")
    return action


def _step(task, places):
    params, backend = task["params"], task["backend"]
    label = f'step "{task["id"]}"'
    if backend not in BACKEND_PARTS:
        raise PlanError(f"{label}: this robot has no {backend}")
    part, first = BACKEND_PARTS[backend]
    # Drives keep away from every surface in the plan, whichever step names it.
    if "surface" in params:
        _surface(params, label)
    goal = None
    if part == BASE:
        action = "go"
        try:
            goal = resolve_nav_goal(params, places)
        except NavGoalError as exc:
            raise PlanError(f"{label}: {exc}") from exc
        if "line_up" in params:
            _require(params, "line_up", ("x", "y", "ahead"), label)
        if not 0.0 <= _number(params.get("back_off", 0.0), f"{label} back_off") <= 0.5:
            raise PlanError(f"{label} may back off up to 0.5 m")
    elif part == ARM:
        action = _arm_action(task, backend)
    else:
        action = "wait" if backend == "wait" else "ask"
        if action == "wait":
            seconds = _number(params.get("seconds"), f"{label} seconds")
            if not 0.0 <= seconds <= MAX_WAIT_S:
                raise PlanError(f"{label} may wait up to {MAX_WAIT_S:.0f} s")
    timeout = params.get("timeout_s")
    if timeout is not None and _number(timeout, f"{label} timeout_s") <= 0.0:
        raise PlanError(f"{label} timeout_s must be positive")
    title = params.get("title")
    return Step(
        id=task["id"],
        part=part,
        action=action,
        title=title if isinstance(title, str) and title else task["id"],
        first_method=first,
        depends_on=tuple(task["depends_on"]),
        params=params,
        success_check=task["success_check"],
        methods=_strings(params.get("methods", []), f"{label} methods"),
        while_steps=_strings(params.get("while", []), f"{label} while"),
        goal=goal,
        timeout_s=None if timeout is None else float(timeout),
    )


def read_plan(source, places):
    """Return the steps in an order that respects ``depends_on``.

    ``source`` is a graph object, its JSON text or a file as a ``Path``.
    ``places`` maps names to ``NavPose``.
    """
    try:
        if isinstance(source, str):
            # load_graph would take the text for a file name.
            source = json.loads(source)
            if not isinstance(source, dict):
                raise PlanError("the plan is not a JSON object")
        ordered = validate_graph(load_graph(source))
    except (MissionGraphError, OSError, ValueError) as exc:
        raise PlanError(str(exc)) from exc
    steps = [_step(task, places) for task in ordered]
    known = {step.id: step for step in steps}
    for step in steps:
        for other in step.while_steps:
            if other not in known or known[other].part != BASE:
                raise PlanError(f'step "{step.id}" can only last for a base step')
            if step.id in known[other].depends_on:
                raise PlanError(f'step "{step.id}" and "{other}" wait for each other')
    return steps
