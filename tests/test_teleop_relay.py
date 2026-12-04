"""Leader calibration and follower limits."""

import sys
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("rclpy")
pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from teleop_relay import JOINTS, map_goal

LIMITS = (np.array([-1.0] * 4 + [-0.010]), np.array([1.0] * 4 + [0.019]))


def test_joint_names_signs_offsets_and_reversed_gripper():
    result = map_goal(JOINTS[::-1], [1.0, 0.0, 0.2, 0.1, 0.3],
                      np.array([1, -1, 1, 1]), np.array([0.2, 0.1, 0.0, 0.0]),
                      2.0, 0.0, LIMITS)
    np.testing.assert_allclose(result, [0.5, 0.0, 0.2, 0.0, 0.0045], atol=1e-7)


def test_reject_out_of_limit_arm_goal():
    with pytest.raises(ValueError, match="outside follower"):
        map_goal(JOINTS, [1.2, 0, 0, 0, 0], np.ones(4), np.zeros(4), 0, 2, LIMITS)
