# Copyright 2026 OhhO Robotics
# SPDX-License-Identifier: Apache-2.0
"""OpenVLA action decoding. No checkpoint and no ROS."""

import numpy as np

from lerobot_engine.models.openvla import action_vector, predict_action_kwargs


def test_predict_action_requests_bridge_statistics():
    assert predict_action_kwargs() == {
        "unnorm_key": "bridge_orig",
        "do_sample": False,
    }


def test_numpy_action_flattens_to_a_vector():
    out = action_vector(np.array([[0.1, -0.2, 0.3]], dtype=np.float64))
    assert out.shape == (3,)
    assert out.dtype == np.float32
    assert np.allclose(out, [0.1, -0.2, 0.3])
