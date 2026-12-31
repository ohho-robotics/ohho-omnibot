#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Compare arm methods scored on the same 50 simulated cube picks.

    python scripts/compare_pick_scores.py ACT=runs/act "Diffusion Policy=runs/dp"

Each folder holds a ``vla_gazebo_eval.json``. The first one named is the one to
beat. A run on other tries is refused, because its score means something else.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import sys

sys.path.insert(
    0,
    str(Path(__file__).resolve().parents[1] / "omnibot-ai-ros2" / "omnibot_lerobot"),
)
from omnibot_lerobot.pick_tries import NAME, load_tries, lost_answers  # noqa: E402


def likely_range(wins: int, tries: int) -> tuple[float, float]:
    """95% Wilson interval: the true rate is probably in here."""
    z = 1.959964
    rate, scale = wins / tries, 1 + z * z / tries
    middle = rate + z * z / (2 * tries)
    spread = z * math.sqrt(rate * (1 - rate) / tries + z * z / (4 * tries * tries))
    return (middle - spread) / scale, (middle + spread) / scale


def chance(only_a: int, only_b: int) -> float:
    """How often luck alone gives a gap this big (exact McNemar test).

    Only tries that one method solved and the other did not say anything about
    which is better.
    """
    n = only_a + only_b
    tail = sum(math.comb(n, k) for k in range(min(only_a, only_b) + 1))
    return min(1.0, 2 * tail / 2**n)


def read_run(folder: str) -> dict:
    path = Path(folder)
    path = path / "vla_gazebo_eval.json" if path.is_dir() else path
    run = json.loads(path.read_text(encoding="utf-8"))
    seeds = [row["seed"] for row in load_tries()["tries"]]
    layout = load_tries()["layout"]
    if run.get("run_status") != "ran":
        raise SystemExit(f"{path}: this run did not finish")
    if run["seeds"] != seeds or f"Scene layout: {layout}." not in run["notes"]:
        raise SystemExit(f"{path}: not scored on the {NAME} tries")
    return run


def table(runs: dict[str, dict]) -> str:
    first = next(iter(runs))
    solved = {
        name: {row["seed"] for row in run["trials_detail"] if row["success"]}
        for name, run in runs.items()
    }
    lines = [
        f"| Method | Picks | Likely range | Only it / only {first} | By luck "
        "| Answer time p50 / p95 (ms) | Late | Lost |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    for name, run in runs.items():
        wins, tries = len(solved[name]), run["trials"]
        low, high = likely_range(wins, tries)
        mine, theirs = len(solved[name] - solved[first]), len(solved[first] - solved[name])
        against = "" if name == first else f"{mine} / {theirs}"
        luck = "" if name == first else f"{chance(mine, theirs):.2f}"
        time = run["latency_ms"] or {"p50": "?", "p95": "?"}
        lines.append(
            f"| {name} | {wins} of {tries} | {low:.0%} to {high:.0%} | {against} | {luck} "
            f"| {time['p50']} / {time['p95']} "
            f"| {run['guard_trips']['stale_inference']} | {lost_answers(run)} |"
        )
    return "\n".join(lines)


def main(argv: list[str]) -> int:
    if not argv or any("=" not in item for item in argv):
        print(__doc__)
        return 2
    print(table({k: read_run(v) for k, v in (item.split("=", 1) for item in argv)}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
