# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""State machine behind program_supervisor.py. No ROS imports.

The node supplies the process launcher, the signal sender and a snapshot of the
ROS graph, so every transition can be tested without ROS or a real process.
"""

from __future__ import annotations

import json
import signal
from dataclasses import dataclass

SCHEMA = "ohho.programs/v1"

STOPPED = "stopped"
STARTING = "starting"
RUNNING = "running"
STOPPING = "stopping"
FAILED = "failed"
EXTERNAL = "external"
UNAVAILABLE = "unavailable"

# Seconds after a stop request before the next, harder signal.
TERM_AFTER = 15.0
KILL_AFTER = 20.0
# The ROS graph keeps a dead node for a moment. Ignore it for this long.
GRAPH_SETTLE = 5.0

SIGKILL = getattr(signal, "SIGKILL", 9)


@dataclass(frozen=True)
class Program:
    id: str
    label: str
    description: str
    package: str
    launch: str
    args: tuple = ()
    nodes: tuple = ()
    ready_topics: tuple = ()
    needs_topics: tuple = ()
    packages: tuple = ()

    def command(self, sim: bool) -> list:
        flag = "true" if sim else "false"
        cmd = ["ros2", "launch", self.package, self.launch]
        cmd.extend(f"{key}:={flag if value == '$sim' else value}" for key, value in self.args)
        return cmd


def parse_programs(document) -> list:
    """Validate the programs file. Raises ValueError on anything unexpected."""
    entries = document.get("programs") if isinstance(document, dict) else None
    if not isinstance(entries, list) or not entries:
        raise ValueError("programs file needs a non-empty 'programs' list")
    programs = []
    seen = set()
    for entry in entries:
        if not isinstance(entry, dict):
            raise ValueError("each program must be a mapping")
        for key in ("id", "label", "description", "package", "launch"):
            if not isinstance(entry.get(key), str) or not entry[key].strip():
                raise ValueError(f"program needs a '{key}'")
        if entry["id"] in seen:
            raise ValueError(f"duplicate program id {entry['id']!r}")
        seen.add(entry["id"])
        args = entry.get("args") or {}
        if not isinstance(args, dict) or not all(isinstance(v, str) for v in args.values()):
            raise ValueError(f"{entry['id']}: args must map names to quoted strings")
        lists = {}
        for key in ("nodes", "ready_topics", "needs_topics", "packages"):
            value = entry.get(key) or []
            if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
                raise ValueError(f"{entry['id']}: {key} must be a list of strings")
            lists[key] = tuple(value)
        programs.append(
            Program(
                id=entry["id"],
                label=entry["label"],
                description=entry["description"],
                package=entry["package"],
                launch=entry["launch"],
                args=tuple(args.items()),
                **lists,
            )
        )
    return programs


def parse_command(text: str):
    """Return (program_id, action), or None for anything that is not a command."""
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    if not isinstance(data, dict):
        return None
    program_id, action = data.get("id"), data.get("action")
    if not isinstance(program_id, str) or action not in ("start", "stop"):
        return None
    return program_id, action


@dataclass
class _Run:
    process: object = None
    stop_requested: float | None = None
    signals_sent: int = 0
    failure: str = ""
    ended: float | None = None


class Supervisor:
    """Owns the processes it starts. One process group per program."""

    def __init__(self, programs, *, spawn, send_signal, package_exists, sim: bool = False):
        self._programs = {p.id: p for p in programs}
        self._runs = {p.id: _Run() for p in programs}
        self._spawn = spawn
        self._send_signal = send_signal
        self._sim = sim
        self._missing = {
            p.id: [name for name in p.packages if not package_exists(name)] for p in programs
        }

    def handle(self, program_id: str, action: str, *, now: float, nodes) -> str:
        """Apply one command. Returns a line for the log."""
        program = self._programs.get(program_id)
        if program is None:
            return f"ignored unknown program {program_id!r}"
        if action == "stop":
            return self._stop(program, now)
        return self._start(program, now, nodes)

    def _start(self, program, now, nodes) -> str:
        run = self._runs[program.id]
        if run.process is not None:
            return f"{program.id} is already running"
        if self._missing[program.id]:
            return f"{program.id} is unavailable"
        if self._is_external(program, run, now, nodes):
            return f"{program.id} is already running outside the supervisor"
        fresh = _Run()
        try:
            fresh.process = self._spawn(program.id, program.command(self._sim))
        except OSError as exc:
            fresh.failure = f"could not start: {exc.strerror or exc}"
        self._runs[program.id] = fresh
        return fresh.failure or f"started {program.id}"

    def _stop(self, program, now) -> str:
        run = self._runs[program.id]
        if run.process is None:
            run.failure = ""
            return f"{program.id} is not running under the supervisor"
        if run.stop_requested is None:
            run.stop_requested = now
            run.signals_sent = 1
            self._send_signal(run.process, signal.SIGINT)
        return f"stopping {program.id}"

    def stop_all(self, now: float) -> None:
        for program in self._programs.values():
            if self._runs[program.id].process is not None:
                self._stop(program, now)

    def busy(self) -> bool:
        return any(run.process is not None for run in self._runs.values())

    def kill_all(self) -> None:
        for run in self._runs.values():
            if run.process is not None:
                self._send_signal(run.process, SIGKILL)

    def tick(self, now: float) -> None:
        """Reap finished processes and escalate stops that are taking too long."""
        for run in self._runs.values():
            if run.process is None:
                continue
            code = run.process.poll()
            if code is not None:
                # Anything left in the group would keep holding cameras or ports.
                self._send_signal(run.process, SIGKILL)
                if run.stop_requested is None:
                    run.failure = f"exited on its own with code {code}"
                run.process = None
                run.ended = now
                continue
            if run.stop_requested is None:
                continue
            waited = now - run.stop_requested
            if run.signals_sent == 1 and waited >= TERM_AFTER:
                self._send_signal(run.process, signal.SIGTERM)
                run.signals_sent = 2
            elif run.signals_sent == 2 and waited >= KILL_AFTER:
                self._send_signal(run.process, SIGKILL)
                run.signals_sent = 3

    def _is_external(self, program, run, now, nodes) -> bool:
        if run.ended is not None and now - run.ended < GRAPH_SETTLE:
            return False
        return any(name in nodes for name in program.nodes)

    def status(self, *, now: float, nodes, published) -> dict:
        """``nodes`` are live node names, ``published`` topics with a publisher."""
        entries = []
        for program in self._programs.values():
            state, detail = self._state(program, now, nodes, published)
            entries.append(
                {
                    "id": program.id,
                    "label": program.label,
                    "description": program.description,
                    "state": state,
                    "detail": detail,
                }
            )
        return {"schema": SCHEMA, "programs": entries}

    def _state(self, program, now, nodes, published):
        run = self._runs[program.id]
        waiting = [t for t in program.needs_topics if t not in published]
        needs = "needs " + ", ".join(waiting) if waiting else ""
        if run.process is not None:
            if run.stop_requested is not None:
                return STOPPING, ""
            if program.ready_topics:
                pending = [t for t in program.ready_topics if t not in published]
                ready = not pending
            else:
                pending = [n for n in program.nodes if n not in nodes]
                ready = not pending and not waiting
            if ready:
                return RUNNING, needs
            return STARTING, needs or "waiting for " + ", ".join(pending)
        if self._missing[program.id]:
            return UNAVAILABLE, "not installed: " + ", ".join(self._missing[program.id])
        if self._is_external(program, run, now, nodes):
            return EXTERNAL, "started outside OhhO View"
        if run.failure:
            return FAILED, run.failure
        return STOPPED, needs
