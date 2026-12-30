"""Headless tests for ohho-os Recorder bridge (no ROS spin)."""

from __future__ import annotations

import os
import sys
from pathlib import Path

import numpy as np
import pytest

REPO = Path(__file__).resolve().parents[3]
ENGINES = REPO / "omnibot-ai-engines"
sys.path.insert(0, str(REPO / "omnibot-ai-ros2" / "omnibot_lerobot"))
if str(ENGINES) not in sys.path:
    sys.path.insert(0, str(ENGINES))

try:
    import ohho  # noqa: F401
except ImportError:
    ohho = None

# A module-level importorskip raises during collection. On pytest 7.4 that
# aborts the rest of this package, so the VR and session tests never run.
pytestmark = pytest.mark.skipif(ohho is None, reason="ohho is not installed")


def test_ohho_recorder_writes_valid_dataset(tmp_path: Path):
    from omnibot_lerobot.ohho_teleop_recorder import OhhoTeleopRecorder
    from data_engine.scripts.validate_dataset import validate

    rec = OhhoTeleopRecorder("local/unit_test", fps=10.0)
    rec.start_episode("test task")
    for i in range(3):
        state = np.linspace(0, 0.1, 9, dtype=np.float32)
        action = state.copy()
        wrist = np.zeros((8, 8, 3), dtype=np.uint8) + i
        bev = np.zeros((8, 8, 3), dtype=np.uint8) + i * 2
        rec.capture_frame(
            state,
            action,
            wrist,
            bev,
            wall_timestamp=float(i) / 10.0,
            wrist_timestamp=float(i) / 10.0,
            bev_timestamp=float(i) / 10.0 + 0.005,
        )
    out = tmp_path / "dataset"
    os.makedirs(out, exist_ok=True)
    rec.save_episode(str(out), "test task", 10.0, "local/unit_test")
    assert validate(out, verbose=False)


@pytest.mark.parametrize(
    "method", ["drive", "move_joints", "move_ee", "gripper", "offboard_velocity"]
)
def test_shim_has_every_method_the_recorder_wraps(method: str):
    """CI pins an ohho-os that wraps only the first two; newer ones wrap all."""
    from omnibot_lerobot.ohho_teleop_recorder import _RosStateShim

    assert callable(getattr(_RosStateShim(), method, None))


def test_saved_rows_keep_state_and_action_after_a_discard(tmp_path: Path):
    import pyarrow.parquet as pq
    from omnibot_lerobot.ohho_teleop_recorder import OhhoTeleopRecorder

    image = np.zeros((8, 8, 3), dtype=np.uint8)
    states = [np.arange(9, dtype=np.float32) / 10 + i for i in range(3)]
    actions = [state + 0.5 for state in states]

    rec = OhhoTeleopRecorder("local/unit_test", fps=10.0)
    rec.start_episode("discarded")
    rec.capture_frame(states[2], actions[2], image, image, wall_timestamp=99.0)
    rec.discard_episode()

    rec.start_episode("kept")
    for i, (state, action) in enumerate(zip(states, actions)):
        # Uneven wall times: the saved timestamps still step by 1 / fps.
        rec.capture_frame(state, action, image, image, wall_timestamp=100.0 + i * i)
    rec.save_episode(str(tmp_path), "kept", 10.0, "local/unit_test")

    (path,) = tmp_path.glob("data/chunk-*/episode_*.parquet")
    rows = pq.read_table(path).to_pydict()
    np.testing.assert_allclose(rows["observation.state"], states, rtol=1e-6)
    np.testing.assert_allclose(rows["action"], actions, rtol=1e-6)
    np.testing.assert_allclose(rows["timestamp"], [0.0, 0.1, 0.2], atol=1e-6)
    assert rows["observation.images.wrist.timestamp"] == [100.0, 101.0, 104.0]
