"""Synchronization checks for the teleoperation bag converter."""

import sys
from pathlib import Path

import pytest

pytest.importorskip("rosbag2_py")
pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from bag_to_episode import DEFAULT_FPS, NS_PER_SECOND, synchronize

PERIOD_NS = NS_PER_SECOND // DEFAULT_FPS


def test_action_remains_causal_when_future_command_is_closer():
    step = PERIOD_NS
    state = [(0, "initial"), (step, "state"), (2 * step, "last")]
    goal = [(0, "start"), (step - 40_000_000, "applied"),
            (step + 10_000_000, "future"), (2 * step, "end")]
    wrist = [(0, "first"), (step + 5_000_000, "nearest"), (2 * step, "last")]
    assert list(synchronize((state, goal, wrist)))[1] == ["state", "applied", "nearest"]


def test_gap_is_rejected_instead_of_shortening_the_episode():
    step = PERIOD_NS
    state = [(i * step, i) for i in range(4)]
    wrist = [(0, "first"), (3 * step, "last")]
    with pytest.raises(ValueError, match="no synchronized sample"):
        list(synchronize((state, state, wrist)))



def test_reexport_uses_requested_rate_and_fresh_camera_frames():
    samples = [(i * 25_000_000, i) for i in range(9)]
    assert [frame[2] for frame in synchronize((samples, samples, samples), 20)] == [0, 2, 4, 6, 8]


def test_reexport_rejects_reusing_a_camera_frame():
    samples = [(i * 20_000_000, i) for i in range(4)]
    wrist = [(0, "first"), (30_000_000, "same"), (60_000_000, "last")]
    with pytest.raises(ValueError, match="would repeat"):
        list(synchronize((samples, samples, wrist), 50))
