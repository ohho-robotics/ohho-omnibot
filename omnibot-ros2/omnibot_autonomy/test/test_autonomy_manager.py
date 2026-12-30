# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The Autonomy manager's rules, on a pretend robot and a pretend clock."""

import copy
import json
from pathlib import Path

import pytest
from omnibot_autonomy.attempt import Attempt as RealAttempt
from omnibot_autonomy.manager import BLOCKED_S, AutonomyManager, Outcome, Refused
from omnibot_autonomy.methods import BY_KEY, METHODS, Facts, check, listing, rank
from omnibot_autonomy.plan import PlanError, read_plan

PLAN = Path(__file__).resolve().parents[1] / "config" / "plans" / "cup.json"
CUP = json.loads(PLAN.read_text(encoding="utf-8"))
ALL = frozenset(BY_KEY)


class Attempt:
    def __init__(self, step, method):
        self.step, self.method = step, method
        self.outcome = None
        self.cancelled = False

    def poll(self):
        return self.outcome

    def cancel(self):
        self.cancelled = True


class Robot:
    def __init__(self):
        self.facts_now = Facts(simulation=True, ready=ALL, distance_m=2.0)
        self.carry = False
        self.problem = ""
        self.running = {}
        self.attempts = []
        self.calls = []

    def facts(self, _step):
        return self.facts_now

    def start(self, step, method):
        attempt = Attempt(step, method)
        self.attempts.append(attempt)
        self.running[step.part] = attempt
        self.calls.append(("start", step.id, method.key))
        return attempt

    def hold(self, part):
        self.calls.append(("hold", part))

    def hand_over(self, part):
        self.calls.append(("hand_over", part))

    def not_ready(self):
        return self.problem

    def in_carry(self):
        return self.carry


class World:
    def __init__(self, graph=CUP):
        self.now = 0.0
        self.robot = Robot()
        self.manager = AutonomyManager(self.robot, clock=lambda: self.now)
        self.manager.start("cup", read_plan(copy.deepcopy(graph), {}))
        self.tick()

    def tick(self, seconds=0.1):
        self.now += seconds
        self.manager.tick()

    def running(self):
        return {
            part: (lane.step.id, lane.method.key)
            for part, lane in self.manager.lanes.items()
            if lane.step
        }

    def finish(self, part, ok=True, text="checked", fatal=False):
        self.robot.running[part].outcome = Outcome(ok, text, fatal)
        self.tick()

    def do(self, words):
        self.manager.command(words.split())

    def to_kitchen(self):
        self.robot.carry = True
        self.finish("arm")

    def to_pick(self):
        self.to_kitchen()
        self.finish("base")

    def carrying(self):
        self.to_pick()
        self.finish("arm")
        self.tick()

    @property
    def state(self):
        return self.manager.snapshot()

    def step(self, name):
        return next(s for s in self.state["steps"] if s["id"] == name)


@pytest.fixture
def world():
    return World()


# ── The cup task ──────────────────────────────────────────────────────────────


def test_the_cup_task_runs_in_order_and_ends_with_everything_checked(world):
    assert world.running() == {"arm": ("tuck-in", "moveit")}
    world.to_kitchen()
    assert world.running() == {"base": ("drive-kitchen", "nav2")}
    world.finish("base")
    assert world.running() == {"arm": ("pick-cup", "policy")}
    world.finish("arm")
    world.tick()
    assert world.running() == {
        "arm": ("keep-level", "moveit"),
        "base": ("drive-desk", "nav2"),
    }
    world.finish("base")
    world.tick()
    assert world.running() == {"arm": ("place-cup", "policy")}
    world.finish("arm")
    world.tick()
    world.finish("arm")
    assert world.state["state"] == "done"
    assert {step["state"] for step in world.state["steps"]} == {"done"}


def test_a_failed_method_holds_the_arm_and_the_next_one_takes_over(world):
    world.to_pick()
    failed = world.robot.running["arm"]
    world.robot.calls.clear()
    world.finish("arm", ok=False, text="the fingers closed on nothing")
    assert failed.cancelled
    assert world.robot.calls == [("hold", "arm"), ("start", "pick-cup", "moveit")]
    assert world.running() == {"arm": ("pick-cup", "moveit")}
    assert world.state["lanes"]["arm"]["why"] == (
        "Learned policy failed, next in the list"
    )
    texts = [entry["text"] for entry in world.manager.log]
    assert "Learned policy: the fingers closed on nothing" in texts
    world.finish("arm")
    assert world.step("pick-cup")["state"] == "done"


def test_when_every_method_fails_a_person_is_asked_and_nothing_starts(world):
    world.to_pick()
    world.finish("arm", ok=False, text="missed")
    world.finish("arm", ok=False, text="missed again")
    world.tick()
    question = world.state["question"]
    assert question["step"] == "pick-cup"
    assert question["text"] == "Pick up the cup: MoveIt: missed again. What now?"
    assert question["options"] == ["retry", "take arm", "skip", "end"]
    started = len(world.robot.attempts)
    for _ in range(50):
        world.tick()
    assert len(world.robot.attempts) == started
    world.do("retry")
    world.tick()
    assert world.running() == {"arm": ("pick-cup", "policy")}


def test_the_mission_can_be_set_to_end_when_every_method_fails(world):
    world.do("failure end")
    world.to_pick()
    world.finish("arm", ok=False)
    world.finish("arm", ok=False)
    world.tick()
    assert world.state["state"] == "failed"
    assert world.running() == {}


def test_a_method_that_never_answers_fails_at_its_time_limit(world):
    world.to_pick()
    world.tick(BY_KEY["policy"].timeout_s + 1)
    assert world.running() == {"arm": ("pick-cup", "moveit")}


def test_a_result_nobody_can_check_is_a_question_and_not_a_success(world):
    world.to_pick()
    world.finish("arm", ok=None, text="the policy stopped")
    assert world.step("pick-cup")["state"] == "waiting"
    assert world.state["question"]["options"] == ["done", "retry", "skip", "end"]
    world.do("done")
    assert world.step("pick-cup")["state"] == "done"


# ── Base and arm together ─────────────────────────────────────────────────────


def test_the_base_waits_until_the_arm_is_folded(world):
    world.robot.running["arm"].outcome = Outcome(True, "moved")
    for _ in range(5):
        world.tick()
    assert world.running() == {}
    assert world.step("drive-kitchen")["text"] == "the arm is not folded for driving"
    world.robot.carry = True
    world.tick()
    assert world.running() == {"base": ("drive-kitchen", "nav2")}


def test_a_mission_that_stands_still_asks_instead_of_waiting_for_ever(world):
    world.finish("arm")
    world.tick(BLOCKED_S + 1)
    world.tick(BLOCKED_S + 1)
    assert "not folded" in world.state["question"]["text"]


def test_a_dropped_cup_stops_the_base_at_once(world):
    world.carrying()
    base = world.robot.running["base"]
    world.finish("arm", ok=False, text="the cup is gone", fatal=True)
    assert base.cancelled
    assert ("hold", "base") in world.robot.calls
    assert world.running() == {}
    assert "the cup is gone" in world.state["question"]["text"]


def test_the_arm_does_not_pick_while_the_base_drives():
    graph = copy.deepcopy(CUP)
    graph["subtasks"][2]["depends_on"] = ["tuck-in"]
    world = World(graph)
    world.to_kitchen()
    for _ in range(5):
        world.tick()
    assert world.running() == {"base": ("drive-kitchen", "nav2")}
    assert world.step("pick-cup")["text"] == "the base is still driving"


# ── Stop, pause and a lost link ───────────────────────────────────────────────


def test_an_emergency_stop_pauses_and_the_reset_does_not_resume(world):
    world.carrying()
    both = dict(world.robot.running)
    world.manager.on_stop(True)
    assert all(attempt.cancelled for attempt in both.values())
    assert world.state["state"] == "paused"
    with pytest.raises(Refused):
        world.do("resume")
    world.manager.on_stop(False)
    started = len(world.robot.attempts)
    for _ in range(50):
        world.tick()
    assert len(world.robot.attempts) == started
    world.do("resume")
    world.tick()
    world.tick()
    assert set(world.running()) == {"arm", "base"}


def test_nothing_starts_while_the_stop_is_on():
    robot = Robot()
    manager = AutonomyManager(robot)
    manager.on_stop(True)
    with pytest.raises(Refused):
        manager.start("cup", read_plan(copy.deepcopy(CUP), {}))
    assert robot.attempts == []


def test_nothing_starts_while_the_arm_motors_are_off(world):
    world.manager.on_stop(True)
    world.manager.on_stop(False)
    world.robot.problem = "the arm motors are off"
    with pytest.raises(Refused, match="motors"):
        world.do("resume")
    world.robot.problem = ""
    world.do("resume")
    world.tick()
    assert world.running() == {"arm": ("tuck-in", "moveit")}
    world.robot.problem = "the arm motors are off"
    world.tick()
    assert world.state["state"] == "paused"
    assert world.running() == {}


def test_a_lost_link_finishes_the_step_and_then_holds(world):
    world.manager.on_person(True)
    world.to_kitchen()
    world.manager.on_person(False)
    world.tick()
    assert world.running() == {"base": ("drive-kitchen", "nav2")}
    world.finish("base")
    world.tick()
    assert world.state["state"] == "paused"
    assert world.running() == {}


def test_a_lost_link_during_a_drive_with_the_cup_finishes_the_drive(world):
    world.manager.on_person(True)
    world.carrying()
    world.manager.on_person(False)
    world.tick()
    assert set(world.running()) == {"arm", "base"}
    world.finish("base")
    world.tick()
    assert world.state["state"] == "paused"
    assert world.step("drive-desk")["state"] == "done"


@pytest.mark.parametrize(("rule", "state"), [("stop", "paused"), ("carry_on", "running")])
def test_the_lost_link_rule_can_be_changed(world, rule, state):
    world.do(f"link {rule}")
    world.manager.on_person(True)
    world.manager.on_person(False)
    world.tick()
    assert world.state["state"] == state


def test_someone_coming_back_in_time_keeps_the_mission_running(world):
    world.manager.on_person(True)
    world.manager.on_person(False)
    world.manager.on_person(True)
    world.to_kitchen()
    assert world.state["state"] == "running"
    assert world.running() == {"base": ("drive-kitchen", "nav2")}


# ── What a person can do ──────────────────────────────────────────────────────


def test_a_person_takes_the_base_while_the_arm_keeps_the_cup_level(world):
    world.carrying()
    arm = world.robot.running["arm"]
    world.do("take base")
    world.tick()
    assert ("hand_over", "base") in world.robot.calls
    assert world.running() == {"arm": ("keep-level", "moveit")}
    assert not arm.cancelled
    world.do("give base")
    world.tick()
    assert set(world.running()) == {"arm", "base"}


def test_a_step_done_by_hand_can_be_marked_as_done(world):
    world.to_pick()
    world.do("take arm")
    world.tick()
    world.do("done")
    assert world.step("pick-cup")["state"] == "done"
    world.do("give arm")
    world.tick()
    world.tick()
    assert set(world.running()) == {"arm", "base"}


def test_ask_me_names_the_choice_and_waits(world):
    world.do("pick base ask")
    world.to_kitchen()
    assert world.running() == {}
    assert world.state["question"]["text"] == "Use Nav2 for Drive to the kitchen?"
    world.do("use base rl_nav")
    world.tick()
    assert world.running() == {"base": ("drive-kitchen", "rl_nav")}
    assert world.state["lanes"]["base"]["why"] == "chosen by a person"


def test_changing_method_by_hand_holds_first(world):
    world.to_pick()
    old = world.robot.running["arm"]
    world.robot.calls.clear()
    world.do("use arm moveit")
    world.tick()
    assert old.cancelled
    assert world.robot.calls == [("hold", "arm"), ("start", "pick-cup", "moveit")]


def test_a_person_cannot_choose_a_method_that_fails_a_check(world):
    world.to_kitchen()
    world.robot.facts_now = Facts(simulation=True, ready=ALL, distance_m=8.0)
    with pytest.raises(Refused, match="too far"):
        world.do("use base rl_nav")
    assert world.running() == {"base": ("drive-kitchen", "nav2")}


def test_skip_pause_and_end(world):
    world.do("skip")
    assert world.step("tuck-in")["state"] == "skipped"
    world.do("pause")
    world.tick()
    assert world.running() == {}
    world.do("end")
    assert world.state["state"] == "ended"
    with pytest.raises(Refused):
        world.do("resume")


@pytest.mark.parametrize("words", ["", "fly", "use arm", "take legs", "pick base me"])
def test_unknown_commands_change_nothing(world, words):
    before = world.state
    with pytest.raises(Refused):
        world.do(words)
    assert world.state == before


# ── Choosing a method ─────────────────────────────────────────────────────────


def _step(name):
    return next(s for s in read_plan(copy.deepcopy(CUP), {}) if s.id == name)


def test_without_proof_a_method_is_simulation_only():
    facts = Facts(simulation=False, ready=ALL, distance_m=1.0)
    verdicts = rank(_step("drive-kitchen"), facts)
    assert not any(verdict.ok for verdict in verdicts)
    assert "simulation only" in verdicts[0].reason
    proven = Facts(ready=ALL, proof=frozenset({"nav2"}), distance_m=1.0)
    assert rank(_step("drive-kitchen"), proven)[0].method.key == "nav2"


def test_the_method_list_says_what_can_run_and_why_not():
    facts = Facts(
        simulation=True,
        ready=ALL - {"moveit"},
        missing={"moveit": "MoveIt is not running"},
        latency_ms={"policy": 40.0},
    )
    found = {entry["key"]: entry for entry in listing(facts, "act")}
    assert list(found) == [method.key for method in METHODS]
    assert found["policy"]["name"] == "Learned policy (ACT)"
    assert found["policy"]["ready"] and not found["policy"]["proven"]
    assert not found["moveit"]["ready"]
    assert "MoveIt is not running" in found["moveit"]["why"]
    on_robot = Facts(ready=ALL, proof=frozenset({"nav2"}))
    ready = [entry["key"] for entry in listing(on_robot) if entry["ready"]]
    assert ready == ["nav2"]


def test_a_slow_policy_is_not_used():
    facts = Facts(simulation=True, ready=ALL, latency_ms={"policy": 240.0})
    first = rank(_step("pick-cup"), facts)[0]
    assert first.method.key == "moveit"
    assert "240 ms" in first.reason
    late = Facts(simulation=True, ready=ALL, latency_ms={"policy": float("nan")})
    assert not check(BY_KEY["policy"], _step("pick-cup"), late).ok


def test_rl_navigation_only_does_short_moves_it_can_measure():
    step = _step("drive-kitchen")
    for distance, ok in ((2.9, True), (3.1, False), (None, False)):
        facts = Facts(simulation=True, ready=ALL, distance_m=distance)
        assert check(BY_KEY["rl_nav"], step, facts).ok is ok


def test_a_method_that_is_not_running_says_so():
    facts = Facts(simulation=True, missing={"policy": "no policy is loaded"})
    verdict = check(BY_KEY["policy"], _step("pick-cup"), facts)
    assert not verdict.ok
    assert "no policy is loaded" in verdict.reason


# ── Reading plans ─────────────────────────────────────────────────────────────


def _broken(change):
    graph = copy.deepcopy(CUP)
    change(graph["subtasks"])
    return graph


@pytest.mark.parametrize(
    "change",
    [
        lambda s: s[0]["params"].pop("pose"),
        lambda s: s[0]["params"].update(action="dance"),
        lambda s: s[2]["params"].pop("object"),
        lambda s: s[2]["params"]["surface"].update(top=float("inf")),
        lambda s: s[1]["params"].pop("x"),
        lambda s: s[1]["params"]["line_up"].pop("ahead"),
        lambda s: s[1].update(backend="aerial_mission"),
        lambda s: s[3]["params"].update({"while": ["pick-cup"]}),
        lambda s: s[4].update(depends_on=["pick-cup", "keep-level"]),
        lambda s: s[2]["params"].update(timeout_s=-1),
        lambda s: s[0].update(depends_on=["place-cup"]),
    ],
)
def test_a_plan_that_cannot_run_is_refused_before_anything_moves(change):
    with pytest.raises(PlanError):
        read_plan(_broken(change), {})


def test_the_existing_kitchen_plan_is_accepted():
    from omnibot_lerobot.sim_mission_runner import NavPose, example_graph_path

    places = {
        name: NavPose(name, 0.0, 0.0, 0.0, "map") for name in ("kitchen", "desk")
    }
    steps = read_plan(example_graph_path(), places)
    assert [(step.part, step.action) for step in steps] == [
        ("base", "go"),
        ("base", "go"),
        ("arm", "task"),
        ("base", "go"),
    ]


def test_wait_and_ask_steps():
    graph = copy.deepcopy(CUP)
    task = {"preconditions": [], "success_check": "x"}
    graph["subtasks"] = [
        {"id": "w", "depends_on": [], "backend": "wait", "params": {"seconds": 5}, **task},
        {
            "id": "q",
            "depends_on": ["w"],
            "backend": "ask_human",
            "params": {"text": "Is the door open?"},
            **task,
        },
    ]
    world = World(graph)
    world.tick(4.0)
    assert world.step("w")["state"] == "running"
    world.tick(2.0)
    world.tick()
    assert world.state["question"]["text"] == "Is the door open?"
    world.do("done")
    world.tick()
    assert world.state["state"] == "done"


@pytest.mark.parametrize("step", ["drive-kitchen", "pick-cup"])
@pytest.mark.parametrize(
    "surface",
    [
        {"x": 1, "y": 1},
        "table",
        None,
        {"x": 1, "y": 1, "yaw": 0, "top": 0.3, "size_x": 0, "size_y": 1},
        {"x": 1, "y": 1, "yaw": 0, "top": 0.3, "size_x": 1, "size_y": 1e9},
    ],
)
def test_a_bad_surface_is_refused_on_any_step(step, surface):
    graph = copy.deepcopy(CUP)
    task = next(t for t in graph["subtasks"] if t["id"] == step)
    task["params"]["surface"] = surface
    with pytest.raises(PlanError, match="surface"):
        read_plan(graph, {})


def _crashes():
    yield
    {}["arm_gripper"]


def test_an_unexpected_error_is_a_failed_try():
    logged = []
    attempt = RealAttempt(_crashes(), lambda: logged.append(True))
    assert attempt.poll() is None
    outcome = attempt.poll()
    assert outcome.ok is False
    assert "KeyError" in outcome.text
    assert logged == [True]


def test_a_part_is_held_after_an_unexpected_error(world):
    world.robot.running["arm"].poll = RealAttempt(_crashes(), lambda: None).poll
    world.robot.calls.clear()
    world.tick()
    world.tick()
    assert ("hold", "arm") in world.robot.calls
    assert world.running() == {}
    assert "KeyError" in world.state["question"]["text"]


def test_an_error_while_cancelling_does_not_escape():
    def steps():
        try:
            yield
        finally:
            raise RuntimeError("no publisher")

    logged = []
    attempt = RealAttempt(steps(), lambda: logged.append(True))
    attempt.poll()
    attempt.cancel()
    assert logged == [True]


def test_a_plan_can_be_sent_as_text_but_a_file_name_cannot():
    steps = read_plan(json.dumps(CUP), {})
    assert [step.id for step in steps] == [step.id for step in read_plan(PLAN, {})]
    for text in (str(PLAN), "[]", "{"):
        with pytest.raises(PlanError):
            read_plan(text, {})
