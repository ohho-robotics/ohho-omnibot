# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""SmolVLA action padding. No checkpoint and no ROS."""

import numpy as np

from lerobot_engine.models.smolvla import robot_action


def test_arm_action_is_padded_to_nine():
    out = robot_action([0.1, -0.2, 0.3, -0.4, 0.5, -0.6])
    assert out.shape == (9,)
    assert out.dtype == np.float32
    assert np.allclose(out[:6], [0.1, -0.2, 0.3, -0.4, 0.5, -0.6])
    assert np.allclose(out[6:], 0.0)


def test_long_action_is_trimmed_to_nine():
    out = robot_action(list(range(12)))
    assert out.shape == (9,)
    assert out[-1] == 8.0
