# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""program_supervisor_logic without ROS or real processes."""

import signal
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))

import program_supervisor_logic as logic  # noqa: E402


class FakeProcess:
    def __init__(self):
        self.code = None

    def poll(self):
        return self.code


class Rig:
    def __init__(self, installed=lambda name: True, sim=False):
        self.spawned = []
        self.signals = []
        self.supervisor = logic.Supervisor(
            shipped(),
            spawn=self._spawn,
            send_signal=lambda process, sig: self.signals.append(sig),
            package_exists=installed,
            sim=sim,
        )

    def _spawn(self, program_id, command):
        process = FakeProcess()
        self.spawned.append((program_id, command, process))
        return process

    def send(self, program_id, action, now=0.0, nodes=()):
        return self.supervisor.handle(program_id, action, now=now, nodes=set(nodes))

    def state(self, program_id, now=0.0, nodes=(), published=()):
        document = self.supervisor.status(now=now, nodes=set(nodes), published=set(published))
        entry = next(p for p in document["programs"] if p["id"] == program_id)
        return entry["state"], entry["detail"]


def shipped():
    with open(ROOT / "config" / "programs.yaml", encoding="utf-8") as handle:
        return logic.parse_programs(yaml.safe_load(handle))


def test_shipped_programs_point_at_launch_files_in_this_repository():
    for program in shipped():
        assert (ROOT.parent / program.package / "launch" / program.launch).is_file(), program.id


def test_shipped_programs_pass_only_declared_launch_arguments():
    for program in shipped():
        path = ROOT.parent / program.package / "launch" / program.launch
        text = path.read_text(encoding="utf-8")
        for key, _ in program.args:
            assert f'"{key}"' in text, f"{program.id}: {key} is not declared"


def test_the_pi_launch_offers_mapping_and_the_cloud_to_the_tablet():
    text = (ROOT / "launch" / "master" / "omnibot_pi.launch.py").read_text(encoding="utf-8")
    assembled = text[text.index("return LaunchDescription("):]
    for name in ("declare_programs", "program_supervisor", "cloud_preview"):
        assert f"            {name},\n" in assembled, name


def test_start_runs_the_listed_launch_file_and_reports_readiness():
    rig = Rig(sim=True)
    assert rig.state("slam_2d") == ("stopped", "needs /scan")
    rig.send("slam_2d", "start")
    assert rig.spawned[0][1] == [
        "ros2",
        "launch",
        "omnibot_navigation",
        "slam_toolbox.launch.py",
        "use_sim_time:=true",
    ]
    assert rig.state("slam_2d", published=["/scan"]) == ("starting", "waiting for /map")
    assert rig.state("slam_2d", published=["/scan", "/map"]) == ("running", "")


def test_second_start_does_not_spawn_again():
    rig = Rig()
    rig.send("slam_2d", "start")
    rig.send("slam_2d", "start")
    assert len(rig.spawned) == 1


def test_unknown_program_is_ignored():
    rig = Rig()
    rig.send("../../bin/sh", "start")
    assert rig.spawned == []


def test_a_program_already_up_is_external_and_not_started_twice():
    rig = Rig()
    rig.send("slam_2d", "start", nodes=["slam_toolbox"])
    assert rig.spawned == []
    assert rig.state("slam_2d", nodes=["slam_toolbox"])[0] == "external"


def test_stop_escalates_until_the_process_exits():
    rig = Rig()
    rig.send("slam_2d", "start")
    rig.send("slam_2d", "stop", now=10.0)
    assert rig.signals == [signal.SIGINT]
    assert rig.state("slam_2d")[0] == "stopping"
    rig.supervisor.tick(10.0 + logic.TERM_AFTER)
    rig.supervisor.tick(10.0 + logic.KILL_AFTER)
    assert rig.signals == [signal.SIGINT, signal.SIGTERM, logic.SIGKILL]
    rig.spawned[0][2].code = -9
    rig.supervisor.tick(31.0)
    assert rig.state("slam_2d", now=31.0, published=["/scan"]) == ("stopped", "")


def test_a_crash_is_reported_and_the_group_is_cleared():
    rig = Rig()
    rig.send("slam_2d", "start")
    rig.spawned[0][2].code = 1
    rig.supervisor.tick(2.0)
    assert rig.state("slam_2d", now=2.0) == ("failed", "exited on its own with code 1")
    assert rig.signals == [logic.SIGKILL]
    rig.send("slam_2d", "start", now=3.0)
    assert len(rig.spawned) == 2


def test_dead_nodes_still_in_the_graph_are_not_called_external():
    rig = Rig()
    rig.send("slam_2d", "start")
    rig.send("slam_2d", "stop")
    rig.spawned[0][2].code = 0
    rig.supervisor.tick(1.0)
    nodes = ["slam_toolbox"]
    assert rig.state("slam_2d", now=2.0, nodes=nodes)[0] == "stopped"
    assert rig.state("slam_2d", now=1.0 + logic.GRAPH_SETTLE, nodes=nodes)[0] == "external"


def test_missing_package_makes_a_program_unavailable():
    rig = Rig(installed=lambda name: name != "rtabmap_slam")
    assert rig.state("mapping_3d") == ("unavailable", "not installed: rtabmap_slam")
    rig.send("mapping_3d", "start")
    assert rig.spawned == []


def test_program_without_ready_topics_waits_for_inputs_and_nodes():
    rig = Rig()
    rig.send("mapping_3d", "start")
    assert rig.state("mapping_3d")[0] == "starting"
    inputs = ["/camera/color/image_raw", "/camera/depth/image_raw"]
    nodes = ["rtabmap", "octomap_server"]
    assert rig.state("mapping_3d", nodes=nodes, published=inputs) == ("running", "")


def test_a_spawn_error_is_reported():
    def broken(program_id, command):
        raise FileNotFoundError(2, "No such file or directory")

    supervisor = logic.Supervisor(
        shipped(), spawn=broken, send_signal=lambda *_: None, package_exists=lambda _: True
    )
    supervisor.handle("slam_2d", "start", now=0.0, nodes=set())
    entry = supervisor.status(now=0.0, nodes=set(), published=set())["programs"][1]
    assert entry["state"] == "failed"


@pytest.mark.parametrize(
    "text",
    [
        "",
        "not json",
        "[]",
        '{"id": "slam_2d"}',
        '{"id": "slam_2d", "action": "kill"}',
        '{"id": 1, "action": "stop"}',
    ],
)
def test_malformed_commands_are_rejected(text):
    assert logic.parse_command(text) is None


@pytest.mark.parametrize(
    "document",
    [None, {}, {"programs": []}, {"programs": [{"id": "x"}]}],
)
def test_bad_programs_files_are_rejected(document):
    with pytest.raises(ValueError):
        logic.parse_programs(document)


def test_the_launch_condition_used_by_robot_launch_can_be_built():
    """robot.launch.py starts the supervisor, so it has to load."""
    pytest.importorskip("launch")
    sys.path.insert(0, str(ROOT.parent / "omnibot_hybrid"))
    from omnibot_hybrid.optional_package import PackageAvailable

    assert PackageAvailable("omnibot_metrics", "false") is not None
