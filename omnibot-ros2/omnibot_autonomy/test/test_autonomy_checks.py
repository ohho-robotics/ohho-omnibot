# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Success checks, the line-up move and the arm's reach. No simulator."""

import json
import math
from pathlib import Path

import pytest
from omnibot_autonomy import checks, line_up
from omnibot_autonomy.checks import PickCheck

PLAN = Path(__file__).resolve().parents[1] / "config" / "plans" / "cup.json"


def _watch(readings, lifted=None):
    check, outcome = PickCheck(), None
    for index, gripper in enumerate(readings):
        outcome = outcome or check.update(gripper, lifted, index * 0.1)
    return outcome


def test_fingers_that_close_fully_hold_nothing():
    outcome = _watch([0.8] * 10 + [-0.1] * 20)
    assert outcome.ok is False
    assert outcome.text == checks.EMPTY_TEXT


def test_fingers_that_stop_early_hold_something():
    assert _watch([0.8] * 10 + [0.15] * 20).ok is True


def test_an_object_that_is_seen_on_the_table_was_not_picked_up():
    assert _watch([0.8] * 10 + [0.15] * 50, lifted=False) is None
    assert _watch([0.8] * 10 + [0.15] * 20, lifted=True).ok is True


def test_a_gripper_that_never_opened_proves_nothing():
    assert _watch([0.15] * 50) is None
    assert _watch([-0.1] * 50) is None


def test_a_gripper_that_still_moves_is_not_judged():
    assert _watch([0.8] * 5 + [0.8 - 0.03 * i for i in range(28)]) is None


def test_placed_compares_with_the_target():
    good = checks.placed((1.02, 2.0, 0.315), (1.0, 2.0), 0.28, 0.07)
    assert good.ok is True
    fell = checks.placed((1.02, 2.0, 0.015), (1.0, 2.0), 0.28, 0.07)
    assert fell.ok is False
    assert fell.fatal is True


@pytest.mark.parametrize("yaw", [0.0, 1.2, math.pi, -2.0])
def test_map_and_robot_points_convert_both_ways(yaw):
    here = (1.0, -2.0, yaw)
    x, y = line_up.to_map(here, *line_up.to_robot(here, 3.0, 4.0))
    assert (x, y) == pytest.approx((3.0, 4.0))


def test_line_up_reaches_the_spot_slowly():
    x = y = yaw = now = 0.0
    settled = line_up.Settled()
    while now < 60.0:
        dx, dy = line_up.to_robot((x, y, yaw), 0.3, -0.1)
        turn = line_up.wrap(0.2 - yaw)
        if settled.update(dx, dy, turn, now):
            break
        vx, vy, wz = line_up.twist(dx, dy, turn)
        assert math.hypot(vx, vy) <= line_up.MAX_SPEED + 1e-9
        assert abs(wz) <= line_up.MAX_TURN
        x, y = line_up.to_map((x, y, yaw), vx * 0.05, vy * 0.05)
        yaw += wz * 0.05
        now += 0.05
    assert now < 20.0
    assert math.dist((x, y), (0.3, -0.1)) < 0.02


def test_only_things_in_the_way_block_the_move():
    ahead, behind, beside = (0.18, 0.0), (-0.18, 0.0), (0.0, 0.18)
    assert line_up.in_the_way([ahead], 0.1, 0.0)
    assert not line_up.in_the_way([behind, beside], 0.1, 0.0)
    assert line_up.in_the_way([behind], -0.1, 0.0)
    assert line_up.in_the_way([beside], 0.0, 0.1)
    assert not line_up.in_the_way([(0.5, 0.0)], 0.1, 0.0)
    # Standing still is always allowed.
    assert not line_up.in_the_way([ahead], 0.0, 0.0)


def test_a_small_diagonal_correction_beside_a_table_is_free():
    # A table edge 32 cm ahead, 1.5 cm from the exact spot. This once stopped it.
    table = [(0.32, -0.18 + 0.02 * i) for i in range(19)]
    for vy in (0.010, -0.010):
        assert not line_up.in_the_way(table, 0.012, vy)
    # The same correction with the table really close.
    assert line_up.in_the_way([(x - 0.13, y) for x, y in table], 0.012, 0.010)


def test_the_obstacle_is_described():
    assert line_up.side(0.3, 0.1) == "in front"
    assert line_up.side(-0.3, 0.1) == "behind"
    assert line_up.side(0.1, 0.3) == "on the left"
    assert line_up.side(0.1, -0.3) == "on the right"


def test_the_planned_places_leave_room_in_front_of_the_stands():
    steps = {s["id"]: s["params"] for s in json.loads(PLAN.read_text())["subtasks"]}
    for drive, work in (("drive-kitchen", "pick-cup"), ("drive-desk", "place-cup")):
        spot, yaw = steps[drive]["line_up"], steps[drive]["yaw"]
        here = (
            spot["x"] - spot["ahead"] * math.cos(yaw),
            spot["y"] - spot["ahead"] * math.sin(yaw),
            yaw,
        )
        edge = [
            line_up.to_robot(here, *point)
            for point in line_up.outline(steps[work]["surface"])
        ]
        assert not line_up.in_the_way(edge, 0.05, 0.0)
        # A few centimetres more would be too close.
        assert line_up.in_the_way([(x - 0.15, y) for x, y in edge], 0.05, 0.0)
        assert (spot["x"], spot["y"]) == (
            steps[work]["object"]["x"], steps[work]["object"]["y"],
        )


def test_pick_warning_is_shown_only_while_a_model_watches():
    heard = {"loaded": True, "active": True, "warning": True, "risk": 0.8, "limit": 0.6}
    assert checks.pick_warning(heard)["warning"] is True
    assert checks.pick_warning({**heard, "active": False}) is None
    assert checks.pick_warning({**heard, "loaded": False}) is None
    assert checks.pick_warning(None) is None
