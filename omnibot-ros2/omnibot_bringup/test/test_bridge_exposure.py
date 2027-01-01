# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""rosbridge must not listen on the LAN unless someone asks for it.

A rosbridge client needs no password and can drive the robot and set ROS
parameters. These checks read the launch sources, so they need no ROS install.
"""

import ast
from pathlib import Path

import pytest

ROS_ROOT = Path(__file__).resolve().parents[2]
BRINGUP = ROS_ROOT / "omnibot_bringup" / "launch"
HYBRID = ROS_ROOT / "omnibot_hybrid"
SIMULATION = BRINGUP / "simulation.launch.py"
ROBOT_LAUNCHES = (
    BRINGUP / "mobile_manipulation.launch.py",
    HYBRID / "launch" / "hybrid_robot.launch.py",
)
SERVERS = ("rosbridge_websocket", "foxglove_bridge", "web_video_server")


def _tree(path):
    return ast.parse(path.read_text(encoding="utf-8"))


def _calls(tree, name):
    return [
        node
        for node in ast.walk(tree)
        if isinstance(node, ast.Call) and getattr(node.func, "id", None) == name
    ]


def _keywords(call):
    return {item.arg: item.value for item in call.keywords}


def _value(node):
    return node.value if isinstance(node, ast.Constant) else None


def _nodes(tree, executable):
    return [
        call
        for call in _calls(tree, "Node")
        if _value(_keywords(call).get("executable")) == executable
    ]


def _argument_default(tree, name):
    for call in _calls(tree, "DeclareLaunchArgument"):
        if call.args and _value(call.args[0]) == name:
            return _value(_keywords(call).get("default_value"))
    return None


def _parameter_keys(node_call):
    parameters = _keywords(node_call).get("parameters")
    return {
        _value(key): value
        for item in (parameters.elts if parameters else [])
        if isinstance(item, ast.Dict)
        for key, value in zip(item.keys, item.values)
    }


def test_no_launch_file_leaves_rosbridge_address_unset():
    """rosbridge listens on every interface when it gets no address."""
    found = 0
    for path in ROS_ROOT.glob("*/launch/**/*.py"):
        for node in _nodes(_tree(path), "rosbridge_websocket"):
            found += 1
            assert "address" in _parameter_keys(node), f"{path.name}: set address"
    assert found >= 3


@pytest.mark.parametrize("path", ROBOT_LAUNCHES, ids=lambda p: p.name)
def test_robot_launches_go_through_the_gateway(path):
    tree = _tree(path)
    for executable in SERVERS:
        assert not _nodes(tree, executable), f"{executable} belongs to the gateway"
    assert "ohho_gateway.launch.py" in path.read_text(encoding="utf-8")
    assert _argument_default(tree, "gateway") == "true"

    forwarded = [
        {_value(k): v for k, v in zip(d.keys, d.values)}
        for d in ast.walk(tree)
        if isinstance(d, ast.Dict) and "start_rosbridge" in map(_value, d.keys)
    ]
    assert len(forwarded) == 1
    assert {"gateway", "start_foxglove"} <= set(forwarded[0])
    assert _value(forwarded[0]["start_web_video"]) == "false"

    # An include assigned to a variable only runs if it is listed.
    loaded = {
        node.id
        for node in ast.walk(tree)
        if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load)
    }
    assert "ohho_gateway" in loaded


def test_simulation_bridges_default_to_loopback():
    tree = _tree(SIMULATION)
    assert _argument_default(tree, "rosbridge_address") == "127.0.0.1"
    for executable in SERVERS:
        (node,) = _nodes(tree, executable)
        address = _parameter_keys(node)["address"]
        assert ast.unparse(address) == "LaunchConfiguration('rosbridge_address')"
    assert any(
        ast.unparse(_keywords(call)["function"]) == "_warn_if_exposed"
        for call in _calls(tree, "OpaqueFunction")
    )


@pytest.mark.parametrize(
    "address, warns",
    [
        ("127.0.0.1", False),
        ("localhost", False),
        ("::1", False),
        ("0.0.0.0", True),
        ("192.168.1.20", True),
        ("", True),
    ],
)
def test_simulation_warns_when_opened_to_the_network(address, warns):
    wanted = ("_LOOPBACK", "_warn_if_exposed")
    body = [
        node
        for node in _tree(SIMULATION).body
        if getattr(node, "name", None) in wanted
        or (isinstance(node, ast.Assign) and node.targets[0].id in wanted)
    ]

    class Configuration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    class Ports:
        ROSBRIDGE, FOXGLOVE, WEB_VIDEO_SERVER = 9090, 8765, 8080

    namespace = {
        "LaunchConfiguration": Configuration,
        "LogInfo": lambda msg: msg,
        "_PORTS": Ports,
    }
    exec(compile(ast.Module(body=body, type_ignores=[]), "simulation", "exec"), namespace)
    actions = namespace["_warn_if_exposed"]({"rosbridge_address": address})
    assert bool(actions) is warns
    if warns:
        assert "WITHOUT authentication" in actions[0]


def test_hybrid_package_declares_rosbridge():
    manifest = (HYBRID / "package.xml").read_text(encoding="utf-8")
    assert "<exec_depend>rosbridge_server</exec_depend>" in manifest
    # omnibot_bringup depends on omnibot_hybrid; the reverse is a cycle.
    assert ">omnibot_bringup<" not in manifest
