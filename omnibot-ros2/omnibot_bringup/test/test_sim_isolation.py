# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Teardown in sim_isolation.py stops only what this test started. No Gazebo."""

import os
import subprocess
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sim_isolation

SLEEP = [sys.executable, "-c", "import time; time.sleep(60)"]
IGNORE_SIGTERM = [
    sys.executable,
    "-c",
    "import signal, time; signal.signal(signal.SIGTERM, signal.SIG_IGN);"
    "print('ready', flush=True); time.sleep(60)",
]


@pytest.fixture
def partition(monkeypatch):
    value = sim_isolation.PARTITION_PREFIX + f"unit_{os.getpid()}"
    monkeypatch.setenv("GZ_PARTITION", value)
    return value


def _spawn(command, partition_value):
    env = dict(os.environ, GZ_PARTITION=partition_value)
    # A new session, like a server that has lost its wrapper.
    return subprocess.Popen(
        command, env=env, start_new_session=True, stdout=subprocess.PIPE
    )


def test_stops_own_process_even_if_it_ignores_sigterm(partition):
    process = _spawn(IGNORE_SIGTERM, partition)
    try:
        process.stdout.readline()
        found, alive = sim_isolation.stop_started_processes(grace=0.5)
        assert [item[0] for item in found] == [process.pid]
        assert alive == []
    finally:
        process.kill()
        process.wait()


def test_leaves_other_processes_and_reports_them(partition):
    other_test = _spawn(SLEEP, partition + "_other")
    unrelated = _spawn(SLEEP, "somebody_elses_simulator")
    try:
        found, _ = sim_isolation.stop_started_processes(grace=0.5)
        assert found == []
        assert other_test.poll() is None
        assert unrelated.poll() is None
        with pytest.raises(RuntimeError, match=f"pid {other_test.pid}:"):
            sim_isolation.require_clean_start()
    finally:
        for process in (other_test, unrelated):
            process.kill()
            process.wait()
