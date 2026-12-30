"""The ways to move each part, and the fixed rules that pick one. No ROS.

A method that fails a check is never used, however high it ranks. The same
situation always gives the same choice, and every choice comes with a reason.
"""

import math
from dataclasses import dataclass

from omnibot_autonomy.plan import ARM, BASE

# RL navigation was trained on short moves and has no map.
RL_NAV_MAX_M = 3.0
# Slower than this and the picture a policy acts on is out of date.
POLICY_MAX_MS = 100.0


@dataclass(frozen=True)
class Method:
    """One way to move one part."""

    key: str
    name: str
    part: str
    mode: str  # the mux mode it needs
    actions: tuple
    runs_on: str
    timeout_s: float
    max_ms: float | None = None
    max_distance_m: float | None = None


# In default order, best first.
METHODS = (
    Method("nav2", "Nav2", BASE, "nav2", ("go",), "robot", 300.0),
    Method(
        "rl_nav", "RL navigation", BASE, "rl_nav", ("go",), "robot", 60.0,
        max_ms=POLICY_MAX_MS, max_distance_m=RL_NAV_MAX_M,
    ),
    Method(
        "moveit", "MoveIt", ARM, "moveit",
        ("pose", "keep", "pick", "place"), "robot", 180.0,
    ),
    Method(
        "policy", "Learned policy", ARM, "policy",
        ("pick", "place", "task"), "robot or GPU PC", 60.0, max_ms=POLICY_MAX_MS,
    ),
    Method(
        "rl_arm", "RL arm policy", ARM, "rl_arm", ("pick",), "robot", 60.0,
        max_ms=POLICY_MAX_MS,
    ),
)
BY_KEY = {method.key: method for method in METHODS}
# ``model_type`` values of policy_node, in words.
MODEL_NAMES = {
    "act": "ACT",
    "diffusion": "Diffusion Policy",
    "smolvla": "SmolVLA",
    "openvla": "OpenVLA",
    "serve": "OhhO Serve",
}


@dataclass(frozen=True)
class Facts:
    """What the rules look at. Built fresh for each choice."""

    simulation: bool = False
    ready: frozenset = frozenset()  # methods whose programs are running
    missing: dict = None  # method -> what it is waiting for
    proof: frozenset = frozenset()  # methods with a valid proof
    latency_ms: dict = None  # method -> latest measured answer time
    distance_m: float | None = None  # base steps: straight line to the goal


@dataclass(frozen=True)
class Verdict:
    method: Method
    ok: bool
    reason: str


def unavailable(method, facts):
    """Why this method cannot run now, whatever the step. Empty when it can."""
    if method.key not in facts.ready:
        why = (facts.missing or {}).get(method.key, "it is not running")
        return f"{method.name} is not available: {why}"
    if not facts.simulation and method.key not in facts.proof:
        return f"{method.name} has no proof yet, so it is simulation only"
    latency = (facts.latency_ms or {}).get(method.key)
    if method.max_ms is not None and latency is not None:
        if not math.isfinite(latency) or latency > method.max_ms:
            return (
                f"{method.name} answers in {latency:.0f} ms, "
                f"{method.max_ms:.0f} ms at most"
            )
    return ""


def listing(facts, model_type=None):
    """Every method and whether it can run now, for ``/ohho/autonomy/state``.

    ``model_type`` is the learned model in memory. It names the one entry that
    can run any of them.
    """
    found = []
    for method in METHODS:
        why = unavailable(method, facts)
        name = method.name
        if method.key == "policy" and model_type:
            name = f"{name} ({MODEL_NAMES.get(model_type, model_type)})"
        found.append(
            {
                "key": method.key,
                "name": name,
                "part": method.part,
                "ready": not why,
                "why": why,
                "proven": method.key in facts.proof,
            }
        )
    return found


def check(method, step, facts):
    """Can this method do this step now? The first failed check is the reason."""
    if step.action not in method.actions:
        return Verdict(method, False, f"{method.name} cannot do this kind of step")
    if step.methods and method.key not in step.methods:
        return Verdict(method, False, "not in the plan for this step")
    why = unavailable(method, facts)
    if why:
        return Verdict(method, False, why)
    limit = method.max_distance_m
    if limit is not None:
        if facts.distance_m is None:
            return Verdict(method, False, "the distance to the goal is not known")
        if facts.distance_m > limit:
            return Verdict(
                method,
                False,
                f"{facts.distance_m:.1f} m is too far for {method.name} "
                f"({limit:.0f} m at most)",
            )
    return Verdict(method, True, "")


def rank(step, facts):
    """Every method for this part, usable ones first and in the order to try."""
    part = [method for method in METHODS if method.part == step.part]
    if step.methods:
        order = {key: index for index, key in enumerate(step.methods)}
        source = "first in the plan"
    else:
        order = {step.first_method: -1}
        source = "named in the plan"
    part.sort(key=lambda method: order.get(method.key, len(METHODS)))
    verdicts = [check(method, step, facts) for method in part]
    usable = [verdict for verdict in verdicts if verdict.ok]
    ranked = []
    skipped = [
        verdict.reason
        for verdict in verdicts
        if not verdict.ok and step.action in verdict.method.actions
        and (not step.methods or verdict.method.key in step.methods)
    ]
    for index, verdict in enumerate(usable):
        if index == 0 and verdict.method.key == part[0].key:
            reason = source
        elif index == 0:
            reason = "; ".join(skipped) or "next in the list"
        else:
            reason = "next in the list"
        ranked.append(Verdict(verdict.method, True, reason))
    return ranked + [verdict for verdict in verdicts if not verdict.ok]
