# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Keep the Gazebo launch tests independent of each other.

launch starts Gazebo through a ruby wrapper. At shutdown it signals only that
wrapper, and the real ``gz sim`` server can outlive it. The next test then
reads /odom from two simulators. Each test therefore:

- calls ``isolate`` at import, before launch and rclpy read the environment
- calls ``require_clean_start`` before it launches anything
- calls ``assert_single_simulator`` once its own simulator is up
- imports ``TestSimulatorStopped``, which runs after launch has shut down

Every process a test starts inherits its unique GZ_PARTITION. That value is
how leftovers are found, so nothing else on the machine is signalled.
"""

import atexit
import os
import signal
import subprocess
import time
import unittest
import uuid

import launch_testing

PARTITION_PREFIX = "omnibot_sim_test_"


def _log(text):
    print(text, flush=True)


def isolate(name, domain_id):
    """Give this test process, and all it starts, its own gz and ROS graph."""
    os.environ["GZ_PARTITION"] = f"{PARTITION_PREFIX}{name}_{uuid.uuid4().hex[:12]}"
    os.environ["ROS_DOMAIN_ID"] = str(domain_id)
    # The post-shutdown test does not run when launch dies early.
    atexit.register(stop_started_processes)
    _log(
        f"EVIDENCE isolation partition={os.environ['GZ_PARTITION']} "
        f"domain={domain_id}"
    )


def _tagged_processes():
    """Return (pid, partition, command) for each live process a sim test started."""
    found = []
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == os.getpid():
            continue
        try:
            with open(f"/proc/{entry}/environ", "rb") as handle:
                environ = handle.read().split(b"\0")
            with open(f"/proc/{entry}/cmdline", "rb") as handle:
                command = handle.read().replace(b"\0", b" ").decode(errors="replace")
        except OSError:
            continue  # Exited meanwhile, or owned by another user.
        for item in environ:
            key, _, value = item.decode(errors="replace").partition("=")
            if key == "GZ_PARTITION" and value.startswith(PARTITION_PREFIX):
                found.append((int(entry), value, command.strip()))
    return found


def started_processes():
    """Return the live processes that this test started."""
    own = os.environ["GZ_PARTITION"]
    return [item for item in _tagged_processes() if item[1] == own]


def _describe(processes):
    return "; ".join(f"pid {pid}: {command}" for pid, _, command in processes)


def stop_started_processes(grace=5.0):
    """Stop what this test started. Return (found, still_alive)."""
    found = started_processes()
    alive = found
    for signum in (signal.SIGTERM, signal.SIGKILL):
        for pid, _, _ in alive:
            try:
                os.kill(pid, signum)
            except ProcessLookupError:
                pass
        deadline = time.monotonic() + grace
        while alive and time.monotonic() < deadline:
            time.sleep(0.1)
            alive = started_processes()
        if not alive:
            break
    return found, alive


def require_clean_start(discovery_seconds=2.0):
    """Fail before launch if an earlier simulator is running or visible."""
    leftovers = [
        item for item in _tagged_processes() if item[1] != os.environ["GZ_PARTITION"]
    ]
    if leftovers:
        raise RuntimeError(
            "another simulator test is still running or left processes behind: "
            + _describe(leftovers)
        )

    import rclpy

    context = rclpy.Context()
    rclpy.init(context=context)
    try:
        node = rclpy.create_node("sim_clean_start_check", context=context)
        time.sleep(discovery_seconds)
        odom = [info.node_name for info in node.get_publishers_info_by_topic("/odom")]
        managers = [
            name
            for name, _ in node.get_service_names_and_types()
            if name.endswith("/list_controllers")
        ]
        node.destroy_node()
    finally:
        rclpy.shutdown(context=context)
    _log(f"EVIDENCE clean_start odom_publishers={odom} controller_managers={managers}")
    if odom or managers:
        raise RuntimeError(
            "a previous simulator is still visible on ROS_DOMAIN_ID="
            f"{os.environ['ROS_DOMAIN_ID']} before launch: "
            f"/odom publishers={odom}, controller managers={managers}"
        )


def gz_publishers(topic):
    """Return the gz transport publisher lines for a topic, one per process."""
    completed = subprocess.run(
        ["gz", "topic", "-i", "-t", topic],
        capture_output=True,
        text=True,
        timeout=20,
        check=False,
    )
    publishers = []
    in_publishers = False
    for line in completed.stdout.splitlines():
        if line.startswith("Publishers"):
            in_publishers = True
        elif not line.startswith(" "):
            in_publishers = False
        elif in_publishers:
            publishers.append(line.strip())
    return publishers


def assert_single_simulator(case, node):
    """Fail unless exactly one simulator feeds /odom, in gz and in ROS."""
    gz_odom = gz_publishers("/odom")
    ros_odom = [info.node_name for info in node.get_publishers_info_by_topic("/odom")]
    _log(f"EVIDENCE single_simulator gz_odom={gz_odom} ros_odom={ros_odom}")
    case.assertEqual(
        len(gz_odom), 1, f"expected one gz /odom source, saw {gz_odom}"
    )
    case.assertEqual(
        len(ros_odom), 1, f"expected one ROS /odom publisher, saw {ros_odom}"
    )


@launch_testing.post_shutdown_test()
class TestSimulatorStopped(unittest.TestCase):
    def test_no_process_left(self):
        found, alive = stop_started_processes()
        _log(
            f"EVIDENCE teardown outlived_launch=[{_describe(found)}] "
            f"still_alive=[{_describe(alive)}]"
        )
        self.assertFalse(alive, "processes survived teardown: " + _describe(alive))
