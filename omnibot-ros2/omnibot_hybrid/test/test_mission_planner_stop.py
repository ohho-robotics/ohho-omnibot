"""A stop must end the mission, not pause it."""

from types import SimpleNamespace
from unittest.mock import MagicMock

import pytest
from action_msgs.msg import GoalStatus
from std_msgs.msg import Bool, String

from omnibot_hybrid.mission_planner import MissionPlanner

LATCHED = String(data='{"latched": true, "reason": "estop"}')
CLEAR = String(data='{"latched": false, "reason": ""}')


def _future(value):
    return SimpleNamespace(result=lambda: value)


@pytest.fixture()
def planner():
    node = MissionPlanner()
    node._locations = {"kitchen": {"x": 1.0, "y": 2.0}}
    node._nav_client = MagicMock()
    node._nav_cancel_client = MagicMock()
    for name in ("_mode_pub", "_arm_mode_pub", "_policy_enable_pub", "_rl_goal_pub"):
        setattr(node, name, MagicMock())
    yield node
    node.destroy_node()


def _last(pub):
    return pub.publish.call_args[0][0].data


def _start(planner, text="navigate:kitchen,vla:wave"):
    """Start a mission. Return a Nav2 goal handle and the goal-response callback."""
    planner._on_command(String(data=text))
    respond = planner._nav_client.send_goal_async.return_value.add_done_callback
    return MagicMock(accepted=True), respond.call_args[0][0]


def _result_callback(handle):
    return handle.get_result_async.return_value.add_done_callback.call_args[0][0]


def test_stop_aborts_mission_and_cancels_nav2(planner):
    handle, respond = _start(planner)
    respond(_future(handle))
    assert planner._phase == "navigating"

    planner._on_estop(Bool(data=True))
    assert planner._phase == "idle"
    assert planner._mission is None
    handle.cancel_goal_async.assert_called_once()
    planner._nav_cancel_client.call_async.assert_called_once()
    assert _last(planner._mode_pub) == "teleop"
    assert _last(planner._policy_enable_pub) is False

    # A result that was already on its way must not start the arm phase.
    _result_callback(handle)(
        _future(SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED))
    )
    assert planner._phase == "idle"
    assert _last(planner._mode_pub) == "teleop"


def test_goal_accepted_after_the_stop_is_cancelled(planner):
    handle, respond = _start(planner)
    planner._on_estop(Bool(data=True))
    respond(_future(handle))
    handle.cancel_goal_async.assert_called_once()
    handle.get_result_async.assert_not_called()


def test_new_mission_is_refused_until_reset(planner):
    planner._on_estop(Bool(data=True))
    planner._on_estop(Bool(data=False))
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_not_called()

    planner._on_safety_state(LATCHED)
    planner._on_safety_state(CLEAR)
    planner._nav_client.send_goal_async.assert_not_called()
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_called_once()


def test_cancel_cancels_the_nav2_goal(planner):
    handle, respond = _start(planner)
    respond(_future(handle))
    planner._on_cancel(String())
    handle.cancel_goal_async.assert_called_once()
    assert planner._phase == "idle"


@pytest.mark.parametrize(
    "status,phase",
    [
        (GoalStatus.STATUS_SUCCEEDED, "vla"),
        (GoalStatus.STATUS_ABORTED, "idle"),
        (GoalStatus.STATUS_CANCELED, "idle"),
    ],
)
def test_arm_phase_starts_only_after_nav2_arrives(planner, status, phase):
    handle, respond = _start(planner)
    respond(_future(handle))
    _result_callback(handle)(_future(SimpleNamespace(status=status)))
    assert planner._phase == phase


def test_the_autonomy_manager_keeps_the_robot_while_it_has_a_task(planner):
    planner.count_publishers = lambda _topic: 1
    planner._on_autonomy_state(String(data='{"state": "paused"}'))
    planner._on_command(String(data="navigate:kitchen"))
    planner._on_cancel(String())
    planner._nav_client.send_goal_async.assert_not_called()
    planner._mode_pub.publish.assert_not_called()

    planner._on_autonomy_state(String(data='{"state": "done"}'))
    planner._on_command(String(data="autonomy start cup"))
    assert planner._phase == "idle"
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_called_once()


def test_an_autonomy_task_ends_a_mission_that_is_running(planner):
    handle, respond = _start(planner)
    respond(_future(handle))
    planner._mode_pub.reset_mock()
    planner._on_autonomy_state(String(data='{"state": "running"}'))
    assert planner._phase == "idle"
    assert planner._mission is None
    handle.cancel_goal_async.assert_called_once()
    planner._mode_pub.publish.assert_not_called()


def test_missions_work_again_after_the_autonomy_manager_died(planner):
    planner.count_publishers = lambda _topic: 0
    planner._on_autonomy_state(String(data='{"state": "running"}'))
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_called_once()


@pytest.mark.parametrize("mode", ["teleop", "xbox"])
def test_a_person_taking_over_ends_the_mission(planner, mode):
    handle, respond = _start(planner)
    respond(_future(handle))
    # The mux still reports the old mode for a moment. That is nobody taking over.
    planner._on_active_mode(String(data="teleop"))
    planner._on_active_mode(String(data="nav2"))
    assert planner._phase == "navigating"

    modes_sent = planner._mode_pub.publish.call_count
    planner._on_active_mode(String(data=mode))
    assert planner._phase == "idle"
    assert planner._mission is None
    handle.cancel_goal_async.assert_called_once()
    planner._nav_cancel_client.call_async.assert_called_once()
    assert _last(planner._policy_enable_pub) is False
    # The person's choice stands.
    assert planner._mode_pub.publish.call_count == modes_sent
    planner._on_active_mode(String(data="nav2"))
    assert planner._phase == "idle"
