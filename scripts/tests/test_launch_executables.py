# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Launch executable scanner. No ROS install required."""

from __future__ import annotations

import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
if str(REPO / "scripts") not in sys.path:
    sys.path.insert(0, str(REPO / "scripts"))

import check_launch_executables as scanner  # noqa: E402

GOOD_CFG = (
    "[develop]\nscript_dir=$base/lib/py_pkg\n"
    "[install]\ninstall_scripts=$base/lib/py_pkg\n"
)


def _write(path: Path, text: str) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding="utf-8")


def _repo(root: Path, *, setup_cfg: str | None = GOOD_CFG, launch: str = "") -> Path:
    for name, build_type in (("py_pkg", "ament_python"), ("cc_pkg", "ament_cmake")):
        _write(
            root / name / "package.xml",
            f"<package><name>{name}</name><export>"
            f"<build_type>{build_type}</build_type></export></package>",
        )
    _write(
        root / "py_pkg" / "setup.py",
        'setup(entry_points={"console_scripts": ["talker = py_pkg.talker:main"]})\n',
    )
    if setup_cfg is not None:
        _write(root / "py_pkg" / "setup.cfg", setup_cfg)
    _write(
        root / "cc_pkg" / "CMakeLists.txt",
        "install(PROGRAMS\n  scripts/driver.py\n  # scripts/old.py\n"
        "  DESTINATION lib/${PROJECT_NAME}\n)\n"
        "install(TARGETS server RUNTIME DESTINATION lib/${PROJECT_NAME})\n"
        "install(TARGETS plugin LIBRARY DESTINATION lib)\n"
        "install(FILES scripts/helper.py DESTINATION lib/${PROJECT_NAME})\n",
    )
    _write(root / "py_pkg" / "launch" / "demo.launch.py", launch)
    return root


def test_good_repo_passes(tmp_path: Path):
    launch = (
        'Node(package="py_pkg", executable="talker")\n'
        'Node(package="cc_pkg", executable="driver.py")\n'
        'Node(package="cc_pkg", executable="server")\n'
        'Node(package="rviz2", executable="rviz2")\n'
        '# Node(package="py_pkg", executable="ghost")\n'
    )
    assert scanner.find_problems(_repo(tmp_path, launch=launch)) == ([], 3)


@pytest.mark.parametrize(
    "setup_cfg, missing",
    [
        (None, 2),
        ("[options]\nzip_safe = False\n", 2),
        ("[develop]\nscript_dir=$base/lib/py_pkg\n", 1),
        (GOOD_CFG.replace("py_pkg", "other_pkg"), 2),
    ],
)
def test_missing_setup_cfg_lines_fail(tmp_path: Path, setup_cfg, missing):
    problems, _ = scanner.find_problems(_repo(tmp_path, setup_cfg=setup_cfg))
    assert len(problems) == missing
    assert all("py_pkg/setup.cfg" in problem for problem in problems)


def test_exception_skips_only_the_setup_cfg_check(tmp_path: Path):
    root = _repo(
        tmp_path,
        setup_cfg=None,
        launch='Node(package="py_pkg", executable="ghost")\n',
    )
    problems, _ = scanner.find_problems(root, {"py_pkg": "known"})
    assert len(problems) == 1
    assert "'ghost'" in problems[0]


@pytest.mark.parametrize(
    "call",
    [
        'Node(package="py_pkg", executable="talker.py")',
        'Node(package="py_pkg", executable="talker" if fast else "slow")',
        '_node("py_pkg", "talker_node", "talker")',
        'Node(package="cc_pkg", executable="old.py")',
        'Node(package="cc_pkg", executable="plugin")',
        'Node(package="cc_pkg", executable="helper.py")',
    ],
)
def test_unknown_executable_fails(tmp_path: Path, call):
    problems, _ = scanner.find_problems(_repo(tmp_path, launch=call + "\n"))
    assert len(problems) == 1
    assert "demo.launch.py:1" in problems[0]


def test_helper_modules_next_to_launch_files_are_scanned(tmp_path: Path):
    root = _repo(tmp_path)
    _write(root / "py_pkg" / "launch" / "support.py", '_node("py_pkg", "ghost")\n')
    problems, _ = scanner.find_problems(root)
    assert len(problems) == 1
    assert "support.py:1" in problems[0]


def test_this_repo_is_clean():
    problems, checked = scanner.find_problems(REPO)
    assert problems == []
    assert checked > 50
