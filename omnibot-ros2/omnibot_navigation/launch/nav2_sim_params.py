#!/usr/bin/env python3
# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""Merge sim-only Nav2 deltas onto the real-robot parameter file.

sim_navigation.launch.py is the only caller. The real-robot yaml is not
rewritten on disk. No ROS imports: the CPU CI job unit-tests the merge.
"""

from __future__ import annotations

import copy
import tempfile

import yaml


def load_yaml(path: str) -> dict:
    with open(path, encoding="utf-8") as handle:
        data = yaml.safe_load(handle)
    if not isinstance(data, dict):
        raise ValueError(f"{path} did not contain a YAML mapping")
    return data


def deep_merge(base: dict, overrides: dict) -> dict:
    """Merge ``overrides`` into ``base`` in place. Nested mappings recurse."""
    for key, value in overrides.items():
        current = base.get(key)
        if isinstance(current, dict) and isinstance(value, dict):
            deep_merge(current, value)
        else:
            base[key] = copy.deepcopy(value)
    return base


def merge_nav2_params(base: dict, overrides: dict) -> dict:
    merged = copy.deepcopy(base)
    return deep_merge(merged, overrides)


def write_merged_params(base_path: str, override_path: str) -> str:
    """Write the merged yaml to a temp file and return its path.

    The file is left on disk for the process lifetime. RewrittenYaml reads it
    when the Nav2 nodes start.
    """
    merged = merge_nav2_params(load_yaml(base_path), load_yaml(override_path))
    handle = tempfile.NamedTemporaryFile(
        prefix="nav2_params_sim_",
        suffix=".yaml",
        delete=False,
        mode="w",
        encoding="utf-8",
    )
    try:
        yaml.safe_dump(merged, handle, sort_keys=False)
    finally:
        handle.close()
    return handle.name
