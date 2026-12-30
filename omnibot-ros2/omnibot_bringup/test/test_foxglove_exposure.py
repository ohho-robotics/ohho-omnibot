# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""foxglove_bridge must not listen on the LAN unless someone asks for it.

A foxglove client needs no password and can publish topics, call services and
set ROS parameters. These checks read the sources, so they need no ROS install.
"""

import ast
import re
import shlex
import shutil
import subprocess
from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[3]
ROS_ROOT = REPO / "omnibot-ros2"
LAUNCHES = (
    ROS_ROOT / "omnibot_bringup" / "launch" / "perception.launch.py",
    ROS_ROOT / "omnibot_bringup" / "launch" / "isaac_sim.launch.py",
    ROS_ROOT / "omnibot_navigation" / "launch" / "sim_navigation.launch.py",
)
COMPOSE_FILES = (
    REPO / "docker-compose.yml",
    REPO / "omnibot-digital-twin" / "docker" / "docker-compose.yml",
)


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


@pytest.mark.parametrize("path", LAUNCHES, ids=lambda p: p.name)
def test_launch_binds_foxglove_to_loopback_by_default(path):
    tree = _tree(path)

    (default,) = [
        _value(_keywords(call)["default_value"])
        for call in _calls(tree, "DeclareLaunchArgument")
        if call.args and _value(call.args[0]) == "foxglove_address"
    ]
    assert default == "127.0.0.1"

    (node,) = [
        call
        for call in _calls(tree, "Node")
        if _value(_keywords(call).get("executable")) == "foxglove_bridge"
    ]
    (parameters,) = _keywords(node)["parameters"].elts
    address = dict(zip(map(_value, parameters.keys), parameters.values))["address"]
    assert ast.unparse(address) == "LaunchConfiguration('foxglove_address')"

    # The warning has to be wired in, not only defined.
    wired = _calls(tree, "_warn_if_foxglove_exposed") or [
        call
        for call in _calls(tree, "OpaqueFunction")
        if ast.unparse(_keywords(call)["function"]) == "_warn_if_foxglove_exposed"
    ]
    assert wired

    # A declared argument only exists if its action is in the description.
    if path.name != "sim_navigation.launch.py":
        loaded = {
            item.id
            for item in ast.walk(tree)
            if isinstance(item, ast.Name) and isinstance(item.ctx, ast.Load)
        }
        assert "declare_foxglove_address" in loaded


@pytest.mark.parametrize("path", LAUNCHES, ids=lambda p: p.name)
@pytest.mark.parametrize(
    "enabled, address, warns",
    [
        ("true", "127.0.0.1", False),
        ("true", "localhost", False),
        ("true", "::1", False),
        ("true", "0.0.0.0", True),
        ("true", "192.168.1.20", True),
        ("true", "", True),
        ("false", "0.0.0.0", False),
    ],
)
def test_launch_warns_when_opened_to_the_network(path, enabled, address, warns):
    wanted = ("_LOOPBACK", "_warn_if_foxglove_exposed")
    body = [
        node
        for node in _tree(path).body
        if getattr(node, "name", None) in wanted
        or (isinstance(node, ast.Assign) and getattr(node.targets[0], "id", None) in wanted)
    ]

    class Configuration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    class Ports:
        FOXGLOVE = 8765

    namespace = {
        "LaunchConfiguration": Configuration,
        "LogInfo": lambda msg: msg,
        "_PORTS": Ports,
    }
    exec(compile(ast.Module(body=body, type_ignores=[]), path.name, "exec"), namespace)
    actions = namespace["_warn_if_foxglove_exposed"](
        {"foxglove": enabled, "foxglove_address": address}
    )
    assert bool(actions) is warns
    if warns:
        assert "WITHOUT authentication" in actions[0]


def _bash():
    found = shutil.which("bash")
    # On Windows, System32\bash.exe is the WSL launcher, not a usable shell.
    return None if found is None or "system32" in found.lower() else found


@pytest.mark.skipif(_bash() is None, reason="needs bash")
@pytest.mark.parametrize("path", COMPOSE_FILES, ids=["root", "digital-twin"])
@pytest.mark.parametrize(
    "override, address, warns",
    [(None, "127.0.0.1", False), ("0.0.0.0", "0.0.0.0", True)],
)
def test_compose_foxglove_command_passes_the_address(path, override, address, warns):
    """Run the service's shell script with ros2 stubbed out.

    Reading the YAML is not enough: a line break before --ros-args once left
    every argument out of the ros2 command.
    """
    command = yaml.safe_load(path.read_text(encoding="utf-8"))["services"]["foxglove"]["command"]
    values = {"OHHO_PORT_FOXGLOVE": "8765"}
    if override:
        values["OHHO_FOXGLOVE_ADDRESS"] = override

    def interpolate(match):
        name, default = match.group(1), match.group(2)
        return values.get(name) or default or ""

    command = re.sub(r"\$\{(\w+)(?::-([^}]*))?\}", interpolate, command)
    script = shlex.split(command)[-1]
    stubs = 'source() { :; }\nsleep() { :; }\nros2() { echo "ros2 $*"; }\n'
    result = subprocess.run(
        [_bash(), "-c", stubs + script], capture_output=True, text=True, check=True
    )
    assert result.stdout.strip() == (
        "ros2 run foxglove_bridge foxglove_bridge "
        f"--ros-args -p port:=8765 -p address:={address}"
    )
    assert ("WITHOUT authentication" in result.stderr) is warns
