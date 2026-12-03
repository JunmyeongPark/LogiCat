"""A2: observation.state is picked from /joint_states by name, not by position.

    ~/vla/lerobot/.venv/bin/python -m pytest tests/test_live_ros_state.py -q
"""
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "learning" / "smolvla"), str(ROOT / "learning")]
from live_ros import state_from_joint_states  # noqa: E402


def test_driver_order_is_reordered_to_dataset_order():
    # order the real driver publishes (2026-12-03, observe pose)
    names = ["gripper_left_joint", "gripper_right_joint", "joint1", "joint2", "joint3", "joint4",
             "wheel_left_joint", "wheel_right_joint"]
    pos = [-0.009, -0.009, -0.003, -0.445, -1.068, 1.987, 5.1, 7.9]
    np.testing.assert_allclose(state_from_joint_states(names, pos), [-0.003, -0.445, -1.068, 1.987, -0.009], rtol=1e-6)


def test_missing_joint_fails_loudly():
    with pytest.raises(KeyError):
        state_from_joint_states(["joint1", "joint2"], [0.0, 0.0])
