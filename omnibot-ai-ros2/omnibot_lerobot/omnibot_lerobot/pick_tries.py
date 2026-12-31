# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""The 50 simulated cube picks every arm method is scored on.

``config/cube_pick_50.json`` holds the seed and the exact cube and bin position
of each try. The positions are stored, not only the seeds, so a change to the
scene code cannot quietly turn this into a different test.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any, Mapping, Sequence

NAME = "cube_pick_50"


def load_tries() -> dict[str, Any]:
    file = f"{NAME}.json"
    here = Path(__file__).resolve().parents[1] / "config" / file
    if not here.is_file():
        from ament_index_python.packages import get_package_share_directory

        here = Path(get_package_share_directory("omnibot_lerobot")) / "config" / file
    return json.loads(here.read_text(encoding="utf-8"))


def positions(layout: Any) -> dict[str, list[float]]:
    """Cube and bin as x, y and turn, rounded to a hundredth of a millimetre."""
    return {
        name: [round(float(v), 5) for v in (pose.x, pose.y, pose.yaw)]
        for name, pose in (("cube", layout.cube), ("bin", layout.bin))
    }


def is_full_set(seeds: Sequence[int], layout: str, time_limit_s: float) -> bool:
    """True when a run used every try, in this scene, with this time limit."""
    tries = load_tries()
    return (
        list(seeds) == [row["seed"] for row in tries["tries"]]
        and layout == tries["layout"]
        and float(time_limit_s) == float(tries["time_limit_s"])
    )


def moved_tries(layout_for_seed) -> list[int]:
    """Seeds whose scene no longer matches the stored positions."""
    tries = load_tries()
    return [
        row["seed"]
        for row in tries["tries"]
        if positions(layout_for_seed(row["seed"], tries["layout"]))
        != {"cube": row["cube"], "bin": row["bin"]}
    ]


def held_out_seeds(first_seed: int, episodes: int) -> list[int]:
    """Test tries that a recording would show to the model beforehand."""
    wanted = range(int(first_seed), int(first_seed) + int(episodes))
    return [row["seed"] for row in load_tries()["tries"] if row["seed"] in wanted]


def lost_answers(document: Mapping[str, Any]) -> int:
    """Requests the model never answered. They say nothing about its skill."""
    return int(document.get("inference_errors") or 0)
