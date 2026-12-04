"""Check that each recorded follower state contains all motor currents."""

import sys
from pathlib import Path

import pytest

pytest.importorskip("rosbag2_py")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from record_teleop import JOINTS, JointState, check_currents


def test_accepts_all_currents_in_any_joint_order():
    check_currents(JointState(name=JOINTS[::-1], effort=[0.0, 0.2, -0.1, 0.0, 0.3]))


@pytest.mark.parametrize("effort", [[], [0.0] * 4 + [float("nan")]])
def test_rejects_absent_or_non_finite_currents(effort):
    with pytest.raises(ValueError, match="effort|current"):
        check_currents(JointState(name=JOINTS, effort=effort))
