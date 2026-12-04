"""Read-only OpenCR snapshot parsing and calibrated joint units."""

import math
from pathlib import Path
import sys

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from opencr_joint_states import calibrated_positions, parse_snapshot


def test_signed_registers_and_wrapped_calibration():
    samples = parse_snapshot(b"state,4,-10,-20,4090,0,0,2048,0,0,2048,0,0,100,0,111\r\n")
    assert samples[0] == (4, -10, -20)
    positions = calibrated_positions(samples, [4090, 4, 2048, 2048, 100], [1, -1, 1, 1, 1], None)
    assert positions == pytest.approx([10 * math.tau / 4096] * 2 + [0, 0, 0])


def test_follower_gripper_uses_calibrated_meters_across_encoder_wrap():
    samples = [(0, 0, 0)] * 4 + [(0, 0, 0)]
    result = calibrated_positions(samples, [0] * 5, [1] * 5, (4000, 96))
    assert result[-1] == pytest.approx(0.0045)


@pytest.mark.parametrize("line", [b"error=incomplete_snapshot", b"state,1,2,3"])
def test_no_partial_snapshot_is_published(line):
    with pytest.raises(ValueError):
        parse_snapshot(line)


def test_goal_probe_uses_canonical_axis_order_and_rejects_invalid_goals():
    from opencr_joint_states import JOINTS, JointState, encode_goal

    goal = JointState(name=JOINTS[::-1], position=[0.0, 4.0, 3.0, 2.0, 1.0])
    assert encode_goal(7, goal) == b"g7,1,2,3,4,0\n"
    goal.position[0] = float("nan")
    with pytest.raises(ValueError, match="non-finite"):
        encode_goal(7, goal)
