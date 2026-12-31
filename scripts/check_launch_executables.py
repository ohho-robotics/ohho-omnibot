#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Fail when ``ros2 launch`` could not find an executable built from this repo.

``Node(package=..., executable=...)`` looks only in ``lib/<package>``. Two
mistakes break that, and neither shows up at build time:

* An ament_python package has ``console_scripts`` but its ``setup.cfg`` does
  not set ``[develop] script_dir`` and ``[install] install_scripts`` to
  ``$base/lib/<package>``. The scripts then land in ``bin``.
* A launch file names an executable its package does not install.

For ament_python only ``console_scripts`` count. A ``.py`` file copied into
``lib`` through ``data_files`` keeps its mode, so without the executable bit
launch cannot find it. For ament_cmake the names come from ``install(PROGRAMS)``
and ``install(TARGETS)`` with a ``lib/<package>`` destination.

Packages from outside the repo and names computed at run time are not checked.
No ROS install is needed.
"""

from __future__ import annotations

import ast
import configparser
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from check_launch_packages import (  # noqa: E402
    REPO_ROOT,
    _call_name,
    _const_str,
    _skip_dir,
    _xml_text,
    iter_package_xml,
    os_walk,
)

# Packages allowed to lack the setup.cfg lines for now. Remove the entry once
# the package is fixed.
SETUP_CFG_EXCEPTIONS = {
    "omnibot_orchestration": "fixed in ohho-robotics/ohho-omnibot pull request 132",
}

SETUP_CFG_KEYS = (("develop", "script_dir"), ("install", "install_scripts"))


def console_scripts(setup_py: Path) -> set[str]:
    """Names listed under ``console_scripts`` in a ``setup.py``."""
    names: set[str] = set()
    for node in ast.walk(ast.parse(setup_py.read_text(encoding="utf-8"))):
        if not isinstance(node, ast.Dict):
            continue
        for key, value in zip(node.keys, node.values):
            if _const_str(key) != "console_scripts":
                continue
            for item in ast.walk(value):
                entry = _const_str(item)
                if entry and "=" in entry:
                    names.add(entry.split("=", 1)[0].strip())
    return names


def missing_setup_cfg_lines(setup_cfg: Path, package: str) -> list[str]:
    """The lines ``setup.cfg`` needs but does not have."""
    parser = configparser.ConfigParser(interpolation=None)
    if setup_cfg.is_file():
        parser.read(setup_cfg, encoding="utf-8")
    want = f"$base/lib/{package}"
    return [
        f"[{section}] {key}={want}"
        for section, key in SETUP_CFG_KEYS
        if parser.get(section, key, fallback="").strip() != want
    ]


def cmake_executables(cmake_lists: Path, package: str) -> set[str]:
    """Names a ``CMakeLists.txt`` installs into ``lib/<package>``."""
    text = re.sub(r"#[^\n]*", "", cmake_lists.read_text(encoding="utf-8"))
    text = text.replace("${PROJECT_NAME}", package)
    names: set[str] = set()
    for body in re.findall(r"\binstall\s*\(([^)]*)\)", text):
        words = body.split()
        if not words or words[0] not in {"PROGRAMS", "TARGETS"}:
            continue
        if f"lib/{package}" not in {word.strip('"').rstrip("/") for word in words}:
            continue
        for word in words[1:]:
            if word in {"DESTINATION", "RUNTIME", "ARCHIVE", "LIBRARY", "EXPORT"}:
                break
            names.add(word.strip('"').rsplit("/", 1)[-1])
    return names


def iter_launch_sources(root: Path) -> list[Path]:
    """``*.launch.py`` files, plus helper modules in ``launch`` directories."""
    found: list[Path] = []
    for dirpath, dirnames, filenames in os_walk(root):
        dirnames[:] = [name for name in dirnames if not _skip_dir(name)]
        directory = Path(dirpath)
        in_launch_dir = "launch" in directory.relative_to(root).parts
        for name in filenames:
            if name.endswith(".launch.py") or (in_launch_dir and name.endswith(".py")):
                found.append(directory / name)
    return sorted(found)


def executable_references(source: str) -> list[tuple[int, str, str]]:
    """Return ``(line, package, executable)`` for every literal reference.

    Covers ``package=``/``executable=`` keywords and helpers called like
    ``_node("package", "executable", ...)``.
    """
    refs: list[tuple[int, str, str]] = []
    for node in ast.walk(ast.parse(source)):
        if not isinstance(node, ast.Call):
            continue
        keywords = {kw.arg: kw.value for kw in node.keywords if kw.arg}
        package = _const_str(keywords.get("package"))
        value = keywords.get("executable")
        if "node" in (_call_name(node) or "").lower() and len(node.args) >= 2:
            package = package or _const_str(node.args[0])
            value = value or node.args[1]
        if not package or value is None:
            continue
        options = [value.body, value.orelse] if isinstance(value, ast.IfExp) else [value]
        for option in options:
            executable = _const_str(option)
            if executable:
                refs.append((node.lineno, package, executable))
    return refs


def find_problems(
    root: Path, exceptions: dict[str, str] | None = None
) -> tuple[list[str], int]:
    """Return the problems and how many launch references were checked."""
    exceptions = SETUP_CFG_EXCEPTIONS if exceptions is None else exceptions
    problems: list[str] = []
    installed: dict[str, set[str]] = {}

    for package_xml in iter_package_xml(root):
        directory = package_xml.parent
        rel = directory.relative_to(root).as_posix()
        tree = ET.parse(package_xml).getroot()
        package = _xml_text(tree.find("name"))
        build_type = _xml_text(tree.find("export/build_type"))
        if build_type == "ament_python" and (directory / "setup.py").is_file():
            scripts = console_scripts(directory / "setup.py")
            installed[package] = scripts
            if scripts and package not in exceptions:
                for line in missing_setup_cfg_lines(directory / "setup.cfg", package):
                    problems.append(f"{rel}/setup.cfg: missing '{line}'")
        elif build_type == "ament_cmake" and (directory / "CMakeLists.txt").is_file():
            installed[package] = cmake_executables(
                directory / "CMakeLists.txt", package
            )

    checked = 0
    for path in iter_launch_sources(root):
        rel = path.relative_to(root).as_posix()
        try:
            refs = executable_references(path.read_text(encoding="utf-8"))
        except SyntaxError as exc:
            problems.append(f"{rel}:{exc.lineno or 1}: syntax error: {exc.msg}")
            continue
        for line, package, executable in refs:
            if package not in installed:
                continue
            checked += 1
            if executable not in installed[package]:
                known = ", ".join(sorted(installed[package])) or "none"
                problems.append(
                    f"{rel}:{line}: package '{package}' installs no executable "
                    f"'{executable}' (it has: {known})"
                )
    return problems, checked


def main() -> int:
    problems, checked = find_problems(REPO_ROOT)
    for package, reason in SETUP_CFG_EXCEPTIONS.items():
        print(f"setup.cfg check skipped for {package}: {reason}")
    if problems:
        for problem in problems:
            print(problem, file=sys.stderr)
        print(f"{len(problems)} launch executable problem(s).", file=sys.stderr)
        return 1
    print(f"Checked {checked} launch references to executables built in this repo.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
