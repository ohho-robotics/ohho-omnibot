"""The vendored ohho-sdk port registry is the only place these ports are written."""

from __future__ import annotations

import json
import re
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
CANONICAL = ROOT / "vendor" / "ohho_ports" / "__init__.py"
ENV = ROOT / "vendor" / "ohho_ports" / "ports.env"
SDK_PY = ROOT.parent / "ohho-sdk" / "generated" / "python" / "ohho_ports" / "__init__.py"
SDK_KT = ROOT.parent / "ohho-sdk" / "generated" / "kotlin" / "ohho" / "ports" / "PortsV1.kt"
ASSIGN = re.compile(r"^([A-Z][A-Z0-9_]*) = (\d+)$", re.M)
SKIP_DIRS = {
    ".git",
    ".venv",
    "__pycache__",
    "build",
    "dist",
    "install",
    "node_modules",
    "tests",
    "test",
    "docs",
    "androidTest",
}
SCAN_SUFFIXES = {
    ".py",
    ".kt",
    ".kts",
    ".sh",
    ".ps1",
    ".yml",
    ".yaml",
    ".json",
    ".xml",
    ".toml",
    ".env",
    ".gradle",
    ".properties",
}
SCAN_NAMES = {"Caddyfile", "Dockerfile"}
MIRRORS = (
    ROOT / ".env",
    ROOT / "omnibot-digital-twin" / "docker" / ".env",
    ROOT / "infra" / "observability" / ".env",
)
PY_COPIES = (
    ROOT / "omnibot-ros2" / "omnibot_bringup" / "launch" / "ohho_ports.py",
    ROOT / "omnibot-ros2" / "omnibot_navigation" / "launch" / "ohho_ports.py",
    ROOT / "omnibot-ros2" / "omnibot_hybrid" / "launch" / "ohho_ports.py",
    ROOT / "ohho-gateway" / "ohho_gateway" / "ohho_ports.py",
)
ALLOW = {
    "vendor/ohho_ports/__init__.py",
    "vendor/ohho_ports/ports.env",
    "vendor/ohho_ports/observability/prometheus.json",
    "vendor/ohho_ports/observability/node_exporter.json",
    ".env",
    "omnibot-digital-twin/docker/.env",
    "infra/observability/.env",
    "omnibot-ros2/omnibot_bringup/launch/ohho_ports.py",
    "omnibot-ros2/omnibot_navigation/launch/ohho_ports.py",
    "omnibot-ros2/omnibot_hybrid/launch/ohho_ports.py",
    "ohho-gateway/ohho_gateway/ohho_ports.py",
    "omnibot-android/app/src/main/kotlin/ohho/ports/PortsV1.kt",
}


def _norm(text: str) -> str:
    return text.replace("\r\n", "\n").replace("\r", "\n").strip() + "\n"


def _strip_banner(text: str, marker: str) -> str:
    lines = text.splitlines(keepends=True)
    index = 0
    while index < len(lines) and marker in lines[index] and lines[index].lstrip().startswith(("#", "//")):
        index += 1
    if index < len(lines) and lines[index].strip() == "":
        index += 1
    return "".join(lines[index:])


def _ports() -> dict[str, str]:
    found = dict(ASSIGN.findall(CANONICAL.read_text(encoding="utf-8")))
    assert found, "vendored ohho.ports constants were not found"
    return found


def test_python_vendor_matches_ohho_sdk_when_present() -> None:
    if not SDK_PY.is_file():
        pytest.skip("sibling ohho-sdk checkout is not present")
    vendored = _norm(_strip_banner(CANONICAL.read_text(encoding="utf-8"), "OHHO-PORTS-VENDOR"))
    generated = _norm(SDK_PY.read_text(encoding="utf-8"))
    assert vendored == generated


def test_installed_copies_match_the_canonical_vendor() -> None:
    canonical = _norm(CANONICAL.read_text(encoding="utf-8"))
    for path in PY_COPIES:
        assert _norm(path.read_text(encoding="utf-8")) == canonical, path
    if SDK_KT.is_file():
        kotlin = ROOT / "omnibot-android" / "app" / "src" / "main" / "kotlin" / "ohho" / "ports" / "PortsV1.kt"
        vendored = _norm(_strip_banner(kotlin.read_text(encoding="utf-8"), "OHHO-PORTS-VENDOR"))
        assert vendored == _norm(SDK_KT.read_text(encoding="utf-8"))


def test_registry_keeps_prometheus_off_rosbridge_and_sim_off_foxglove() -> None:
    ports = _ports()
    assert ports["PROMETHEUS"] != ports["ROSBRIDGE"]
    assert ports["SIM_SERVE"] != ports["FOXGLOVE"]
    assert len(set(ports.values())) == len(ports)


def test_env_and_observability_targets_match_the_registry() -> None:
    canonical = _norm(ENV.read_text(encoding="utf-8"))
    ports = _ports()
    for path in MIRRORS:
        assert _norm(path.read_text(encoding="utf-8")) == canonical, path
    for name, number in ports.items():
        assert f"OHHO_PORT_{name}={number}" in canonical
    obs = ROOT / "vendor" / "ohho_ports" / "observability"
    prometheus = json.loads((obs / "prometheus.json").read_text(encoding="utf-8"))
    exporter = json.loads((obs / "node_exporter.json").read_text(encoding="utf-8"))
    assert prometheus[0]["targets"] == [f"localhost:{ports['PROMETHEUS']}"]
    assert exporter[0]["targets"] == [f"node_exporter:{ports['METRICS_EXPORTER']}"]
    assert exporter[0]["labels"]["machine"] == "raspberry_pi"


def test_production_sources_do_not_hardcode_registry_ports() -> None:
    numbers = set(_ports().values())
    pattern = re.compile(r"\b(" + "|".join(sorted(numbers, key=len, reverse=True)) + r")\b")
    hits: list[str] = []
    for path in ROOT.rglob("*"):
        if not path.is_file():
            continue
        if any(part in SKIP_DIRS for part in path.parts):
            continue
        rel = path.relative_to(ROOT).as_posix()
        if rel in ALLOW or path.suffix == ".md" or path.name.startswith("test_"):
            continue
        if path.suffix.lower() not in SCAN_SUFFIXES and path.name not in SCAN_NAMES:
            continue
        text = path.read_text(encoding="utf-8", errors="ignore")
        for lineno, line in enumerate(text.splitlines(), 1):
            if "ports-not-registry" in line:
                continue
            if pattern.search(line):
                hits.append(f"{rel}:{lineno}:{line.strip()[:160]}")
    assert hits == []
