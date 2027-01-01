"""The Xbox controller drives only in Xbox mode, and never on its own."""

import pytest

from omnibot_driver.scripts.xbox_drive import JOY_TIMEOUT_S, STOP, XboxDrive
from omnibot_driver.scripts.xbox_map import command

REST = [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0]
RIGHT_TRIGGER = [0.0, 0.0, 0.0, 0.0, 1.0, -1.0, 0.0, 0.0]
START = [0] * 7 + [1]
CLEAR = '{"armed": true, "latched": false, "reason": ""}'
STOPPED = '{"armed": false, "latched": true, "reason": "startup"}'


def released():
    drive = XboxDrive()
    drive.on_safety_state(CLEAR)
    return drive


@pytest.mark.parametrize(
    "axis,value,expected",
    [
        (5, -1.0, (0.0, -0.07, 0.0)),  # right trigger
        (4, -1.0, (0.0, 0.07, 0.0)),  # left trigger
        (6, 1.0, (0.07, 0.0, 0.0)),  # D-pad sideways
        (7, -1.0, (0.0, -0.07, 0.0)),  # D-pad ahead
        (3, -1.0, (0.0, -0.07, 0.0)),  # right stick ahead
        (2, 1.0, (0.0, 0.0, -0.25)),  # right stick turn
        (0, -1.0, (0.0, 0.0, 0.25)),  # left stick turn
    ],
)
def test_mapping_from_the_real_robot(axis, value, expected):
    axes = list(REST)
    axes[axis] = value
    assert command(axes, []) == pytest.approx(expected)


def test_start_is_turbo():
    assert command(RIGHT_TRIGGER, START) == pytest.approx((0.0, -0.12, 0.0))


def test_silent_in_every_other_mode():
    drive = released()
    for mode in ("teleop", "nav2", "vla", "rl_nav"):
        drive.on_mode(mode)
        assert drive.on_joy(REST, [], 0.0) is None
        assert drive.on_joy(RIGHT_TRIGGER, [], 0.1) is None
        assert drive.on_tick(9.0) is None


def test_a_held_trigger_does_not_move_the_robot_when_the_mode_starts():
    drive = released()
    drive.on_mode("xbox")
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.0) == STOP
    assert drive.on_joy(REST, [], 0.1) == STOP
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.2) == command(RIGHT_TRIGGER, [])

    drive.on_mode("nav2")
    drive.on_mode("xbox")
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.3) == STOP


def test_lost_controller_stops_once_and_must_rest_again():
    drive = released()
    drive.on_mode("xbox")
    drive.on_joy(REST, [], 0.0)
    drive.on_joy(RIGHT_TRIGGER, [], 0.1)
    assert drive.on_tick(0.2) is None
    lost = 0.1 + JOY_TIMEOUT_S + 0.01
    assert drive.on_tick(lost) == STOP
    assert drive.on_tick(lost + 1.0) is None
    assert drive.on_joy(RIGHT_TRIGGER, [], lost + 2.0) == STOP


@pytest.mark.parametrize("state", [None, STOPPED, "", "[]", "{}"])
def test_waits_until_the_stop_is_released(state):
    drive = XboxDrive()
    if state is not None:
        drive.on_safety_state(state)
    drive.on_mode("xbox")
    assert drive.on_joy(REST, [], 0.0) == STOP
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.1) == STOP

    # Released with the trigger held: still nothing until it is let go.
    drive.on_safety_state(CLEAR)
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.2) == STOP
    assert drive.on_joy(REST, [], 0.3) == STOP
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.4) == command(RIGHT_TRIGGER, [])

    drive.on_safety_state(STOPPED)
    assert drive.on_joy(RIGHT_TRIGGER, [], 0.5) == STOP
