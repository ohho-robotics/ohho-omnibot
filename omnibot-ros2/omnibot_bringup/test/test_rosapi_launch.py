# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Every launch file that starts rosbridge_websocket also starts rosapi.

Web clients call /rosapi/nodes, /rosapi/topics and /rosapi/get_time through
rosbridge. Without the rosapi node those calls are never answered. This reads
the launch sources, so it needs no ROS install.
"""

import ast
from pathlib import Path

ROS_ROOT = Path(__file__).resolve().parents[2]
LAUNCH_FILES = sorted(
    path
    for path in ROS_ROOT.glob("*/launch/**/*")
    if path.suffix in (".py", ".xml", ".yaml", ".yml")
)

ROSBRIDGE = ("rosbridge_server", "rosbridge_websocket", "rosbridge_websocket")
ROSAPI = ("rosapi", "rosapi_node", "rosapi")


def _text(node):
    return node.value if isinstance(node, ast.Constant) else None


def _identity(call):
    """(package, executable, name) of a Node(...) or _node(...) call."""
    func = getattr(call.func, "id", None)
    if func == "Node":
        keywords = {item.arg: item.value for item in call.keywords}
        return tuple(_text(keywords.get(key)) for key in ("package", "executable", "name"))
    if func == "_node":
        return tuple(_text(arg) for arg in call.args[:3])
    return None


def _starts(tree, wanted):
    """Return (enclosing block, condition source, variable) for each match."""
    found = []

    def visit(block):
        for statement in block:
            nested = [
                getattr(statement, field)
                for field in ("body", "orelse", "finalbody")
                if isinstance(getattr(statement, field, None), list)
            ]
            if nested:
                for inner in nested:
                    visit(inner)
                continue
            for call in ast.walk(statement):
                if isinstance(call, ast.Call) and _identity(call) == wanted:
                    condition = next(
                        (ast.dump(k.value) for k in call.keywords if k.arg == "condition"),
                        "",
                    )
                    variable = None
                    if isinstance(statement, ast.Assign):
                        variable = statement.targets[0].id
                    found.append((id(block), condition, variable))

    visit(tree.body)
    return found


def _python_launches():
    for path in LAUNCH_FILES:
        if path.suffix == ".py":
            yield path, ast.parse(path.read_text(encoding="utf-8"))


def test_launch_files_with_rosbridge_are_found():
    owners = {path.name for path, tree in _python_launches() if _starts(tree, ROSBRIDGE)}
    assert {"sim.launch.py", "ohho_gateway.launch.py", "robot_vr_support.py"} <= owners


def test_no_xml_or_yaml_launch_starts_rosbridge():
    for path in LAUNCH_FILES:
        if path.suffix != ".py":
            text = path.read_text(encoding="utf-8")
            assert "rosbridge" not in text, f"{path}: add rosapi and cover it here"


def test_rosapi_starts_wherever_rosbridge_does():
    for path, tree in _python_launches():
        bridges = sorted((block, condition) for block, condition, _ in _starts(tree, ROSBRIDGE))
        apis = _starts(tree, ROSAPI)
        assert sorted((block, condition) for block, condition, _ in apis) == bridges, (
            f"{path}: rosapi must start under the same condition as rosbridge"
        )
        # A Node assigned to a variable only launches if it is listed later.
        loaded = {
            item.id
            for item in ast.walk(tree)
            if isinstance(item, ast.Name) and isinstance(item.ctx, ast.Load)
        }
        for _, _, variable in apis:
            assert variable is None or variable in loaded, f"{path}: {variable} is never launched"


def test_packages_that_launch_rosapi_depend_on_it():
    for path, tree in _python_launches():
        if not _starts(tree, ROSAPI):
            continue
        package = ROS_ROOT / path.relative_to(ROS_ROOT).parts[0]
        manifest = (package / "package.xml").read_text(encoding="utf-8")
        assert "<exec_depend>rosapi</exec_depend>" in manifest, f"{package.name}/package.xml"
