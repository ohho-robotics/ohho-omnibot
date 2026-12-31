"""LeRobot 0.3.3 bus support, start-up failures, and incomplete commands.

No serial port is opened. FakeFeetechMotorsBus copies the LeRobot 0.3.3
FeetechMotorsBus signatures (one motor per read/write, keyword-only
normalize), so a call written for the older API fails here the way it would
on the robot.
"""

import ast
import importlib.util
import os
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import test_arm_safety as harness  # noqa: E402 — reuse the rclpy stubs

arm_driver_node = harness.arm_driver_node
REPO = Path(__file__).resolve().parents[3]
HOME = 2048


class FakeMotor:
    def __init__(self, id, model, norm_mode):  # noqa: A002 — LeRobot's name
        self.id = id
        self.model = model
        self.norm_mode = norm_mode


class FakeFeetechMotorsBus:
    """Records traffic. Raises on anything LeRobot 0.3.3 would reject."""

    instances = []
    connect_error = None
    start_ticks = HOME

    def __init__(self, port, motors, calibration=None, protocol_version=0):
        for motor in motors.values():
            assert isinstance(motor, FakeMotor), "0.3.3 needs Motor, not a tuple"
        self.port = port
        self.motors = motors
        self.is_connected = False
        self.registers = {
            name: {"Present_Position": self.start_ticks, "Torque_Enable": 0}
            for name in motors
        }
        self.goals = []
        self.torque_log = []
        self.fail_reads = False
        self.unconfirmed = set()
        type(self).instances.append(self)

    def connect(self, handshake=True):
        self.is_connected = True
        if self.connect_error is not None:
            raise self.connect_error

    def disconnect(self, disable_torque=True):
        assert self.is_connected
        if disable_torque:
            self.torque_log.append(("disconnect", 0))
        self.is_connected = False

    def read(self, data_name, motor, *, normalize=True, num_retry=0):
        return self.registers[motor][data_name]

    def write(self, data_name, motor, value, *, normalize=True, num_retry=0):
        if motor in self.unconfirmed:
            raise ConnectionError(f"no status packet from {motor}")
        self.registers[motor][data_name] = value
        if data_name == "Torque_Enable":
            self.torque_log.append((motor, value))

    def sync_read(self, data_name, motors=None, *, normalize=True, num_retry=0):
        # Normalizing without a registered calibration raises in 0.3.3.
        if normalize:
            raise RuntimeError("bus has no calibration registered.")
        if self.fail_reads:
            raise ConnectionError("no status packet")
        return {name: regs[data_name] for name, regs in self.registers.items()}

    def sync_write(self, data_name, values, *, normalize=True, num_retry=0):
        if data_name == "Goal_Position":
            if normalize:
                raise RuntimeError("bus has no calibration registered.")
            self.goals.append(dict(values))
        for name, value in values.items():
            self.registers[name][data_name] = value
        if data_name == "Torque_Enable":
            self.torque_log.append(("sync", dict(values)))


@pytest.fixture(autouse=True)
def _clean(monkeypatch):
    monkeypatch.delenv("OMNIBOT_ARM_CALIBRATION", raising=False)
    monkeypatch.delenv("OMNIBOT_ARM_ROBOT_ID", raising=False)
    monkeypatch.setattr(FakeFeetechMotorsBus, "instances", [])
    monkeypatch.setattr(FakeFeetechMotorsBus, "connect_error", None)


@pytest.fixture
def lerobot_033(monkeypatch):
    """Install a module tree with the LeRobot 0.3.3 paths only."""
    root = types.ModuleType("lerobot")
    motors = types.ModuleType("lerobot.motors")
    feetech = types.ModuleType("lerobot.motors.feetech")
    motors.Motor = FakeMotor
    motors.MotorNormMode = types.SimpleNamespace(DEGREES="degrees")
    feetech.FeetechMotorsBus = FakeFeetechMotorsBus
    root.motors = motors
    motors.feetech = feetech
    for module in (root, motors, feetech):
        module.__path__ = []
        monkeypatch.setitem(sys.modules, module.__name__, module)
    monkeypatch.delitem(sys.modules, "lerobot.common", raising=False)


@pytest.fixture
def no_lerobot(monkeypatch):
    monkeypatch.setitem(sys.modules, "lerobot", None)


@pytest.fixture
def make_driver(monkeypatch):
    """Load the driver afresh, so its LeRobot import sees this test's modules."""

    def build(**params):
        monkeypatch.delitem(sys.modules, "arm_driver_node", raising=False)
        module = harness._install_ros_stubs()
        original = module.ArmDriverNode.declare_parameter

        def declare(self, name, default=None):
            original(self, name, params.get(name, default))

        monkeypatch.setattr(module.ArmDriverNode, "declare_parameter", declare)
        return module.ArmDriverNode()

    yield build
    sys.modules["arm_driver_node"] = arm_driver_node


def _command(names, positions):
    msg = arm_driver_node.JointState()
    msg.name = list(names)
    msg.position = list(positions)
    return msg


class TestLeRobot033:
    def test_opens_the_follower_with_the_033_api(self, lerobot_033, make_driver):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        assert bus.port == "/dev/ttyACM0"
        assert bus.is_connected
        assert [m.id for m in bus.motors.values()] == [1, 2, 3, 4, 5, 6]
        assert {m.model for m in bus.motors.values()} == {"sts3215"}
        assert node.follower_bus is not None

    def test_reads_raw_ticks(self, lerobot_033, make_driver):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        bus.registers["arm_shoulder_pan"]["Present_Position"] = HOME + 1024
        positions = node._read_follower_positions()
        assert positions[0] == pytest.approx(1.5708, abs=1e-3)
        assert positions[1:] == pytest.approx([0.0] * 5)

    def test_goal_reaches_the_bus_in_raw_ticks_and_one_step(
        self, lerobot_033, make_driver
    ):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        node.joint_command_cb(_command(node.joint_names, [1.0, 0, 0, 0, 0, 0]))
        (goal,) = bus.goals
        assert goal["arm_shoulder_pan"] == HOME + 98  # 0.15 rad
        assert goal["arm_shoulder_lift"] == HOME

    def test_estop_cuts_every_motor_when_one_does_not_answer(
        self, lerobot_033, make_driver
    ):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        node.enable_cb(harness._bool(True))
        bus.torque_log.clear()
        bus.unconfirmed = {"arm_shoulder_pan"}
        node.emergency_stop_cb(harness._bool(True))
        # One packet to all six first, then a confirmed write to each.
        assert bus.torque_log[0] == ("sync", {n: 0 for n in node.joint_names})
        assert [e for e in bus.torque_log[1:]] == [
            (n, 0) for n in node.joint_names if n != "arm_shoulder_pan"
        ]
        assert any("arm_shoulder_pan" in w for w in node.get_logger().warnings)

    def test_shutdown_drops_torque_then_closes(self, lerobot_033, make_driver):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        node.destroy_node()
        assert bus.torque_log[0] == ("sync", {n: 0 for n in node.joint_names})
        assert not bus.is_connected

    def test_leader_is_opened_limp(self, lerobot_033, make_driver):
        make_driver(teleop_mode=True)
        follower, leader = FakeFeetechMotorsBus.instances
        assert leader.port == "/dev/ttyACM1"
        assert leader.torque_log[0][0] == "sync"
        assert all(regs["Torque_Enable"] == 0 for regs in leader.registers.values())
        assert follower.torque_log == []


class TestNoSilentSimulation:
    def test_missing_lerobot_is_an_error(self, no_lerobot, make_driver):
        with pytest.raises(RuntimeError, match="simulate:=true"):
            make_driver()

    def test_failed_connection_is_an_error(
        self, lerobot_033, make_driver, monkeypatch
    ):
        monkeypatch.setattr(
            FakeFeetechMotorsBus, "connect_error", RuntimeError("Missing motor IDs")
        )
        with pytest.raises(RuntimeError, match="/dev/ttyACM0.*Missing motor IDs"):
            make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        assert not bus.is_connected, "the port must not be left open"

    def test_failed_leader_is_an_error_and_releases_the_follower(
        self, lerobot_033, make_driver, monkeypatch
    ):
        real_connect = FakeFeetechMotorsBus.connect

        def connect(self, handshake=True):
            real_connect(self, handshake)
            if self.port == "/dev/ttyACM1":
                raise ConnectionError("leader unplugged")

        monkeypatch.setattr(FakeFeetechMotorsBus, "connect", connect)
        with pytest.raises(RuntimeError, match="leader"):
            make_driver(teleop_mode=True)
        assert [bus.is_connected for bus in FakeFeetechMotorsBus.instances] == [
            False,
            False,
        ]

    def test_simulate_needs_no_lerobot(self, no_lerobot, make_driver):
        node = make_driver(simulate=True)
        assert node.follower_bus is None
        node.joint_command_cb(_command(node.joint_names, [0.1, 0, 0, 0, 0, 0]))
        assert node.sim_positions[0] == pytest.approx(0.1)

    def test_simulate_never_builds_a_bus(self, lerobot_033, make_driver):
        make_driver(simulate=True, teleop_mode=True)
        assert FakeFeetechMotorsBus.instances == []

    def test_unsupported_baudrate_is_an_error(self, lerobot_033, make_driver):
        with pytest.raises(RuntimeError, match="baudrate"):
            make_driver(baudrate=115200)

    def test_failed_read_publishes_nothing(self, lerobot_033, make_driver):
        node = make_driver(teleop_mode=True)
        for bus in FakeFeetechMotorsBus.instances:
            bus.fail_reads = True
        node.joint_state_pub.publish.reset_mock()
        node.leader_state_pub = harness.MagicMock()
        node.publish_states()
        node.joint_state_pub.publish.assert_not_called()
        node.leader_state_pub.publish.assert_not_called()

    def test_first_command_needs_a_measured_pose(self, lerobot_033, make_driver):
        """Stepping from an assumed 0.0 would break the 0.15 rad limit."""
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        bus.fail_reads = True
        node.joint_command_cb(_command(node.joint_names, [0.1] * 6))
        assert bus.goals == []

    @pytest.mark.parametrize(
        "launch", ["simulation.launch.py", "isaac_sim.launch.py", "so101_arm_sim.launch.py"]
    )
    def test_simulation_launches_ask_for_simulation(self, launch):
        path = REPO / "omnibot-ros2/omnibot_bringup/launch" / launch
        nodes = [
            call
            for call in ast.walk(ast.parse(path.read_text(encoding="utf-8")))
            if isinstance(call, ast.Call)
            and any(
                kw.arg == "executable"
                and getattr(kw.value, "value", None) == "arm_driver_node.py"
                for kw in call.keywords
            )
        ]
        (node,) = nodes
        (params,) = [kw.value for kw in node.keywords if kw.arg == "parameters"]
        assert "{'simulate': True}" in ast.unparse(params)


class TestIncompleteCommands:
    POSE = [0.5, -0.4, 0.3, 0.2, -0.1, 0.4]

    @pytest.fixture
    def posed(self, lerobot_033, make_driver):
        node = make_driver()
        (bus,) = FakeFeetechMotorsBus.instances
        for name, tick in zip(node.joint_names, node.radians_to_ticks(self.POSE)):
            bus.registers[name]["Present_Position"] = tick
        return node, bus

    def test_missing_joints_hold_the_measured_pose(self, posed):
        node, bus = posed
        node.joint_command_cb(_command(["arm_shoulder_pan"], [0.6]))
        written = node.ticks_to_radians([bus.goals[-1][n] for n in node.joint_names])
        assert written == pytest.approx([0.6] + self.POSE[1:], abs=0.002)

    def test_missing_joints_hold_the_last_target(self, posed):
        node, bus = posed
        full = [0.55] + self.POSE[1:]
        node.joint_command_cb(_command(node.joint_names, full))
        for _ in range(20):
            node.joint_command_cb(_command(["arm_gripper"], [0.45]))
        written = node.ticks_to_radians([bus.goals[-1][n] for n in node.joint_names])
        assert written == pytest.approx(full[:5] + [0.45], abs=0.002)

    @pytest.mark.parametrize(
        "names, positions",
        [
            ([], []),
            (["shoulder_pan"], [0.5]),
            (["arm_shoulder_pan", "arm_shoulder_lift"], [0.5]),
            (["arm_shoulder_pan"], [float("nan")]),
            (["arm_shoulder_pan"], [float("inf")]),
        ],
    )
    def test_unusable_commands_are_rejected(self, posed, names, positions):
        node, bus = posed
        node.joint_command_cb(_command(names, positions))
        assert bus.goals == []
        assert any("Ignoring joint command" in w for w in node.get_logger().warnings)


    def test_simulated_arm_holds_missing_joints_too(self, no_lerobot, make_driver):
        node = make_driver(simulate=True)
        node.sim_positions = list(self.POSE)
        node.joint_command_cb(_command(["arm_shoulder_pan"], [0.6]))
        assert node.sim_positions == pytest.approx([0.6] + self.POSE[1:])


@pytest.mark.skipif(
    importlib.util.find_spec("lerobot") is None
    or importlib.util.find_spec("scservo_sdk") is None,
    reason="LeRobot with the feetech extra is not installed",
)
def test_real_lerobot_bus_accepts_our_calls(monkeypatch):
    """Real FeetechMotorsBus, fake SDK packets. The port is never opened."""
    import feetech_bus
    from lerobot.motors.feetech import FeetechMotorsBus

    sent = []

    def connect(self, handshake=True):
        self.port_handler.is_open = True

    def sync_write(self, addr, length, ids_values, **_kwargs):
        sent.append((addr, length, dict(ids_values)))

    def write(self, addr, length, motor_id, value, **_kwargs):
        sent.append((addr, length, {motor_id: value}))
        return 0, 0

    monkeypatch.setattr(FeetechMotorsBus, "connect", connect)
    monkeypatch.setattr(FeetechMotorsBus, "_sync_write", sync_write)
    monkeypatch.setattr(FeetechMotorsBus, "_write", write)
    monkeypatch.setattr(
        FeetechMotorsBus,
        "_sync_read",
        lambda self, addr, length, ids, **_k: ({i: 2000 + i for i in ids}, 0),
    )
    bus = feetech_bus.FeetechArmBus("/dev/never-opened", ["a", "b"], [1, 2])
    bus.connect()
    assert bus.read("Present_Position") == {"a": 2001, "b": 2002}
    bus.write("Goal_Position", {"a": 2100, "b": 2200})
    assert sent.pop() == (42, 2, {1: 2100, 2: 2200})
    bus.write("Torque_Enable", {"a": 0, "b": 0})
    assert sent == [(40, 1, {1: 0, 2: 0}), (40, 1, {1: 0}), (40, 1, {2: 0})]
