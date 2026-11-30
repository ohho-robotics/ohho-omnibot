"""Launch files must load ohho.ports from an installed share directory.

colcon copies launch files to ``share/<package>/launch``. That tree does not
contain ``vendor/ohho_ports``. ``sim_desktop.launch.py`` (the noVNC desktop
image) imports the registry before Gazebo starts; a missing module aborts
the launch and ``/clock`` never advances.
"""

from __future__ import annotations

import ast
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BRINGUP_LAUNCH = ROOT / "omnibot-ros2" / "omnibot_bringup" / "launch"
NAV_LAUNCH = ROOT / "omnibot-ros2" / "omnibot_navigation" / "launch"
HYBRID_LAUNCH = ROOT / "omnibot-ros2" / "omnibot_hybrid" / "launch"


def _function_source(path: Path) -> str:
    text = path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    for node in tree.body:
        if isinstance(node, ast.FunctionDef) and node.name == "_load_ohho_ports":
            segment = ast.get_source_segment(text, node)
            if segment:
                return segment
    raise AssertionError(f"_load_ohho_ports is missing from {path}")


def _launch_files_with_loader() -> list[Path]:
    found: list[Path] = []
    for base in (BRINGUP_LAUNCH, NAV_LAUNCH, HYBRID_LAUNCH):
        for path in base.rglob("*.py"):
            if path.name == "ohho_ports.py":
                continue
            if "_load_ohho_ports" in path.read_text(encoding="utf-8"):
                found.append(path)
    gateway = ROOT / "ohho-gateway" / "ohho_gateway" / "cli.py"
    if "_load_ohho_ports" in gateway.read_text(encoding="utf-8"):
        found.append(gateway)
    return found


def test_every_loader_is_the_same_and_packages_install_the_module() -> None:
    loaders = _launch_files_with_loader()
    assert loaders, "no launch files load ohho_ports"
    sources = {_function_source(path) for path in loaders}
    assert len(sources) == 1, "loader copies drifted"
    bringup = (ROOT / "omnibot-ros2" / "omnibot_bringup" / "CMakeLists.txt").read_text(encoding="utf-8")
    navigation = (ROOT / "omnibot-ros2" / "omnibot_navigation" / "CMakeLists.txt").read_text(encoding="utf-8")
    hybrid = (ROOT / "omnibot-ros2" / "omnibot_hybrid" / "setup.py").read_text(encoding="utf-8")
    assert "launch/ohho_ports.py" in bringup
    assert "launch/ohho_ports.py" in navigation
    assert "ohho_ports.py" in hybrid
    assert (ROOT / "ohho-gateway" / "ohho_gateway" / "ohho_ports.py").is_file()


def _run_loader(script: Path) -> subprocess.CompletedProcess[str]:
    return subprocess.run(
        [sys.executable, str(script)],
        capture_output=True,
        text=True,
        check=False,
    )


def test_loader_finds_sibling_in_an_install_prefix_without_vendor() -> None:
    loader = _function_source(BRINGUP_LAUNCH / "sim.launch.py")
    ports = (BRINGUP_LAUNCH / "ohho_ports.py").read_text(encoding="utf-8")
    # Outside the repo so the parent walk cannot see vendor/ohho_ports.
    root = Path(tempfile.mkdtemp(prefix="ohho-ports-install-"))
    try:
        launch = root / "opt" / "omnibot" / "share" / "omnibot_bringup" / "launch"
        nested = launch / "master"
        nested.mkdir(parents=True)
        (launch / "ohho_ports.py").write_text(ports, encoding="utf-8")
        assert not (root / "vendor").exists()

        sibling = launch / "sim.launch.py"
        sibling.write_text(loader + "\nprint(_load_ohho_ports().ROSBRIDGE)\n", encoding="utf-8")
        sibling_run = _run_loader(sibling)
        assert sibling_run.returncode == 0, sibling_run.stderr
        assert sibling_run.stdout.strip() == "9090"

        nested_script = nested / "omnibot_pi.launch.py"
        nested_script.write_text(loader + "\nprint(_load_ohho_ports().WEB_VIDEO_SERVER)\n", encoding="utf-8")
        nested_run = _run_loader(nested_script)
        assert nested_run.returncode == 0, nested_run.stderr
        assert nested_run.stdout.strip() == "8080"

        missing = root / "share-only" / "lonely.launch.py"
        missing.parent.mkdir()
        missing.write_text(loader + "\nprint(_load_ohho_ports().ROSBRIDGE)\n", encoding="utf-8")
        missing_run = _run_loader(missing)
        assert missing_run.returncode != 0
        assert "vendored ohho_ports was not found" in missing_run.stderr
    finally:
        shutil.rmtree(root, ignore_errors=True)
