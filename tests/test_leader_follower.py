"""learning/teleop/leader_follower.py: units, delta following, episode layout read by to_lerobot.py."""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "learning" / "teleop"))
import leader_follower as lf  # noqa: E402


def test_ticks_roundtrip_both_robots():
    q = np.array([0.3, -0.5, 0.4, 0.7, 0.01])
    for off in lf.ROBOT_OFFSETS.values():
        back = lf.ticks_to_q(lf.q_to_ticks(q, off), off)
        assert np.allclose(back, q, atol=2 * np.pi / 4096)


def test_driver_conventions():
    # tick 2048 = motor zero; gripper m = rad * -0.015 (opencr.cpp)
    q = lf.ticks_to_q([2048] * 5, np.zeros(4))
    assert np.allclose(q, 0)
    q = lf.ticks_to_q([2048, 2048, 2048, 2048, 2048 - 1024], np.zeros(4))
    assert np.isclose(q[4], -np.pi / 2 * -0.015)
    # team: joint1 motor turned 90 deg, so URDF 0 is tick 3072
    assert lf.q_to_ticks(np.zeros(5), lf.ROBOT_OFFSETS["team"])[0] == 3072


def test_follow_change_cancels_offsets():
    f_start = np.array([0.1, -0.9, 0.6, 0.3, 0.005])
    l_start = f_start + np.array([0.05, -0.04, 0.03, 0.74, 0.002])  # leader reads differently in the same pose
    move = np.array([0.2, 0.1, -0.1, 0.05, 0.008])
    assert np.allclose(lf.follow_target(f_start, l_start, l_start + move), f_start + move)
    assert np.allclose(lf.follow_target(f_start, l_start, l_start), f_start)


def test_follow_clamps_to_limits():
    t = lf.follow_target(np.zeros(5), np.zeros(5), np.array([10, -10, 10, -10, 1.0]))
    assert np.all(t <= lf.UPPER) and np.all(t >= lf.LOWER)


def test_episode_layout(tmp_path):
    w = lf.EpisodeWriter(tmp_path, "pick up the can", 10.0, dict(follower_robot="team"))
    for ok in (True, False):
        w.start()
        for k in range(3):
            w.add(np.full((48, 64, 3), k * 40, np.uint8), np.arange(5) * 0.1, np.arange(5) * 0.2, 100.0 + k * 0.1)
        w.save(ok)
    eps = sorted((tmp_path / "episodes").glob("ep_*"))
    assert [e.name for e in eps] == ["ep_00000", "ep_00001"]
    meta = json.loads((eps[0] / "meta.json").read_text())
    for key in ("success", "task", "fps", "can_start", "label"):  # keys to_lerobot.py reads
        assert key in meta
    assert meta["success"] and not json.loads((eps[1] / "meta.json").read_text())["success"]
    d = np.load(eps[0] / "data.npz")
    assert d["state"].shape == d["action"].shape == (3, 5) and d["state"].dtype == np.float32
    assert len(list((eps[0] / "rgb").glob("*.jpg"))) == 3
    # numbering continues in an existing run directory
    assert lf.EpisodeWriter(tmp_path, "t", 10.0).next == 2
