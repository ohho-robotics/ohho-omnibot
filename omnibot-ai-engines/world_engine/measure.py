# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""How good a warning is: failures caught, how early, and false alarms."""

from __future__ import annotations

from typing import Any, Sequence

import numpy as np

EARLY_S = 25.0  # Before any good pick in the phase 3 run had finished.
MIN_CAUGHT = 0.5  # Share of failures warned about by EARLY_S.
MAX_FALSE = 0.15  # Share of good picks with any warning.


def warned_at(times: Sequence[float], risk: Sequence[float], limit: float) -> float | None:
    over = np.flatnonzero(np.asarray(risk) >= limit)
    return float(times[over[0]]) if len(over) else None


def pick_limit(worst: Sequence[float], allowed: float = 0.10) -> float:
    """Lowest limit that lets at most ``allowed`` of these good picks raise a warning.

    ``worst`` is the highest risk in each good pick.
    """
    ordered = np.sort(np.asarray(worst, dtype=float))[::-1]
    if not len(ordered):
        raise ValueError("setting a limit needs good picks")
    # No upper cap: a cap would let more good picks through than allowed.
    return max(float(ordered[int(allowed * len(ordered))]) + 1e-6, 0.01)


def summary(tries: Sequence[dict[str, Any]], *, early: float = EARLY_S) -> dict[str, Any]:
    """``tries``: dicts with ``success`` and ``warned_at`` (seconds or None)."""
    bad = [t["warned_at"] for t in tries if not t["success"]]
    good = [t["warned_at"] for t in tries if t["success"]]
    times = sorted(at for at in bad if at is not None)
    caught = sum(at <= early for at in times)
    false = sum(at is not None for at in good)
    return {
        "failures": len(bad),
        "good_picks": len(good),
        "caught_early": caught,
        "caught_ever": len(times),
        "false_alarms": false,
        "median_warning_s": float(np.median(times)) if times else None,
        "passed": bool(bad and good)
        and caught >= MIN_CAUGHT * len(bad)
        and false <= MAX_FALSE * len(good),
    }
