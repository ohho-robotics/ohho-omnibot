"""One person in control, through the real nodes. Callbacks are called directly."""

import json
import time
from unittest.mock import MagicMock

import pytest
import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Empty, String

from omnibot_hybrid.cmd_vel_mux import CmdVelMux
from omnibot_hybrid.mission_planner import MissionPlanner
from omnibot_hybrid.teleop_safety import TeleopSafety

HELD = String(data='{"held": true}')
FREE = String(data='{"held": false}')


def _twist(x):
    msg = Twist()
    msg.linear.x = x
    return msg


def _sent(pub):
    return [call.args[0] for call in pub.publish.call_args_list]


@pytest.fixture()
def safety(tmp_path):
    clock = {"now": 10.0}
    node = TeleopSafety(clock=lambda: clock["now"], audit_dir=tmp_path)
    node.now = clock
    for name in ("_twist_pub", "_joint_pub", "_grant_pub", "_control_pub"):
        setattr(node, name, MagicMock())
    assert node._gate.reset(10.0).ok
    yield node
    node.destroy_node()


class Client:
    def __init__(self, node, name):
        self.node, self.name, self.seq, self.ticket = node, name, 0, None

    def ask(self, action):
        body = {"action": action, "client": self.name}
        self.node._request_cb(String(data=json.dumps(body)))
        if self.node._desk.client == self.name:
            self.ticket = self.node._desk.ticket

    def send(self, **fields):
        self.seq += 1
        body = {"client": self.name, "ticket": self.ticket, "seq": self.seq, **fields}
        self.node._command_cb(String(data=json.dumps(body)))


def test_old_topics_work_until_someone_takes_control(safety):
    safety._heartbeat_cb(Empty())
    safety.now["now"] += 0.1
    safety._twist_cb(_twist(0.2))
    assert _sent(safety._twist_pub)[-1].linear.x > 0.0

    Client(safety, "a").ask("claim")
    assert _sent(safety._twist_pub)[-1].linear.x == 0.0
    safety._twist_pub.reset_mock()
    safety._heartbeat_cb(Empty())
    safety._twist_cb(_twist(0.2))
    safety._twist_pub.publish.assert_not_called()


def test_queued_commands_do_not_restart_the_timeout(safety):
    """The real middleware: messages wait 150 ms before the node reads them."""
    safety.now["now"] = 11.0
    client = rclpy.create_node("queued_client")
    twist = client.create_publisher(Twist, "/cmd_vel/teleop_raw", 10)
    beat = client.create_publisher(Empty, "/ohho/heartbeat", 10)
    try:
        deadline = time.monotonic() + 10.0
        while not (twist.get_subscription_count() and beat.get_subscription_count()):
            assert time.monotonic() < deadline, "teleop_safety was not discovered"
            time.sleep(0.02)
        # Prompt deliveries first: they show what no wait looks like.
        for _ in range(5):
            beat.publish(Empty())
            twist.publish(_twist(0.2))
            for _ in range(10):
                rclpy.spin_once(safety, timeout_sec=0.005)
        assert safety._gate._moving
        assert safety._gate._last_cmd_t == pytest.approx(11.0, abs=0.05)

        beat.publish(Empty())
        twist.publish(_twist(0.2))
        time.sleep(0.15)
        for _ in range(10):
            rclpy.spin_once(safety, timeout_sec=0.005)
    finally:
        client.destroy_node()
    # The clock here stands still, so the wait shows as an older command.
    assert 0.1 < 11.0 - safety._gate._last_cmd_t < 0.29
    assert 11.0 - safety._gate._last_heartbeat > 0.1
    assert safety._gate.seconds_to_trip(11.0) < 0.2


def test_holder_drives_and_their_commands_are_the_heartbeat(safety):
    holder = Client(safety, "a")
    holder.ask("claim")
    holder.send(twist=[0.0, 0.0, 0.0])
    safety.now["now"] += 0.1
    holder.send(twist=[0.2, 0.0, 0.0])
    assert _sent(safety._twist_pub)[-1].linear.x > 0.0

    # The link drops: hand driving stops at 300 ms, long before control is freed.
    safety.now["now"] += 0.3
    safety._tick()
    assert _sent(safety._twist_pub)[-1].linear.x == 0.0
    assert safety._desk.held
    safety.now["now"] += 10.0
    safety._tick()
    assert not safety._desk.held


def test_holder_changes_modes_and_starts_missions(safety):
    holder = Client(safety, "a")
    holder.ask("claim")
    holder.send(base="nav2", arm="moveit")
    holder.send(mode="teleop", mission="navigate:kitchen")
    assert [json.loads(msg.data) for msg in _sent(safety._grant_pub)] == [
        {"base": "nav2", "arm": "moveit"},
        {"both": "teleop", "mission": "navigate:kitchen"},
    ]
    safety._grant_pub.reset_mock()
    other = Client(safety, "b")
    other.ticket = holder.ticket
    other.send(base="vla")
    safety._grant_pub.publish.assert_not_called()


def test_anyone_can_stop(safety):
    holder = Client(safety, "a")
    holder.ask("claim")
    safety._estop_cb(Bool(data=True))
    assert safety._gate.latched
    safety.now["now"] += 0.1
    holder.send(twist=[0.2, 0.0, 0.0])
    assert _sent(safety._twist_pub)[-1].linear.x == 0.0


@pytest.fixture()
def mux():
    node = CmdVelMux()
    for name in ("_out_pub", "_active_mode_pub", "_limit_pub"):
        setattr(node, name, MagicMock())
    yield node
    node.destroy_node()


def test_base_mux_obeys_only_grants_while_held(mux):
    mux._control_state_cb(HELD)
    mux._mode_cb(String(data="nav2"))
    mux._base_mode_cb(String(data="vla"))
    assert mux._active_mode == "teleop"
    mux._grant_cb(String(data='{"base": "vla"}'))
    assert mux._active_mode == "vla"
    mux._grant_cb(String(data='{"both": "nav2"}'))
    assert mux._active_mode == "nav2"
    mux._control_state_cb(FREE)
    mux._mode_cb(String(data="teleop"))
    assert mux._active_mode == "teleop"


def _arm(working, carry, mode="moveit"):
    report = {"mode": mode, "split": True, "working": working, "carry": carry}
    return String(data=json.dumps(report))


def test_base_mux_zeroes_at_once_when_the_arm_starts_working(mux):
    mux._arm_activity_cb(_arm(working=False, carry=False))
    mux._teleop_cb(_twist(0.2))
    assert _sent(mux._out_pub)[-1].linear.x == pytest.approx(0.10)
    mux._out_pub.reset_mock()

    mux._arm_activity_cb(_arm(working=True, carry=False))
    assert _sent(mux._out_pub) == [Twist()]
    mux._teleop_cb(_twist(0.2))
    assert _sent(mux._out_pub)[-1] == Twist()

    mux._arm_activity_cb(_arm(working=True, carry=True))
    mux._teleop_cb(_twist(0.2))
    assert _sent(mux._out_pub)[-1].linear.x == pytest.approx(0.10)


@pytest.fixture()
def planner():
    node = MissionPlanner()
    node._locations = {"kitchen": {"x": 1.0, "y": 2.0}}
    node._nav_client = MagicMock()
    for name in ("_mode_pub", "_arm_mode_pub", "_grant_pub"):
        setattr(node, name, MagicMock())
    yield node
    node.destroy_node()


def test_missions_need_the_person_in_control(planner):
    planner._control.on_state(HELD.data)
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_not_called()

    planner._on_grant(String(data='{"mission": "navigate:kitchen"}'))
    planner._nav_client.send_goal_async.assert_called_once()
    planner._mode_pub.publish.assert_not_called()
    assert json.loads(_sent(planner._grant_pub)[0].data) == {"both": "nav2"}


def test_missions_work_as_before_when_nobody_is_in_control(planner):
    planner._on_command(String(data="navigate:kitchen"))
    planner._nav_client.send_goal_async.assert_called_once()
    assert _sent(planner._mode_pub)[0].data == "nav2"
    planner._grant_pub.publish.assert_not_called()
