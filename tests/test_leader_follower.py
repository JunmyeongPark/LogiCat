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
    out = lf.follow_target(f_start, l_start, l_start + move)
    assert np.allclose(out[:4], f_start[:4] + move[:4])
    assert out[4] == f_start[4]  # gripper not synced: holds the follower's start value
    assert np.allclose(lf.follow_target(f_start, l_start, l_start), f_start)


def test_follow_clamps_joints_and_holds_gripper():
    t = lf.follow_target(np.zeros(5), np.zeros(5), np.array([10, -10, 10, -10, 0.0]))
    assert np.all(t[:4] <= lf.UPPER[:4]) and np.all(t[:4] >= lf.LOWER[:4])
    # pa01 gripper -0.034 m (outside the URDF range) stays put whatever the leader gripper does
    t = lf.follow_target([0, 0, 0, 0, -0.034], [0, 0, 0, 0, -0.013], [0, 0, 0, 0, 0.024])
    assert t[4] == -0.034


def test_episode_layout(tmp_path):
    w = lf.EpisodeWriter(tmp_path, "pick up the can", 10.0, dict(follower_robot="team"))
    for ok in (True, False):
        w.start()
        for k in range(3):
            w.add(np.full((48, 64, 3), k * 40, np.uint8), np.arange(4) * 0.1, np.arange(4) * 0.2, 100.0 + k * 0.1)
        w.save(ok)  # trim off (default -1): all frames kept
    eps = sorted((tmp_path / "episodes").glob("ep_*"))
    assert [e.name for e in eps] == ["ep_00000", "ep_00001"]
    meta = json.loads((eps[0] / "meta.json").read_text())
    for key in ("success", "task", "fps", "can_start", "label"):  # keys to_lerobot.py reads
        assert key in meta
    assert meta["success"] and not json.loads((eps[1] / "meta.json").read_text())["success"]
    d = np.load(eps[0] / "data.npz")
    assert d["state"].shape == d["action"].shape == (3, 4) and d["state"].dtype == np.float32
    assert meta["joints"] == ["joint1", "joint2", "joint3", "joint4"]
    assert len(list((eps[0] / "rgb").glob("*.jpg"))) == 3
    assert "current" not in d  # recorded only when every frame has it
    # numbering continues in an existing run directory
    assert lf.EpisodeWriter(tmp_path, "t", 10.0).next == 2


def test_episode_keeps_follower_current(tmp_path):
    w = lf.EpisodeWriter(tmp_path, "approach", 10.0)
    for k in range(3):
        w.add(np.zeros((8, 8, 3), np.uint8), np.zeros(4), np.zeros(4), k * 0.1, current=[0.0, 0.1 * k, -0.29, -0.02])
    ep, _ = w.save(True)
    d = np.load(ep / "data.npz")
    assert d["current"].shape == (3, 4) and d["current"].dtype == np.float32
    assert np.isclose(d["current"][2, 1], 0.2)


class FakePort:
    """Answers protocol 2.0 sync read of present position for IDs 11-15 with fixed ticks."""

    def __init__(self, ticks):
        self.ticks, self.out, self.sent = ticks, b"", []

    def reset_input_buffer(self):
        self.out = b""

    def write(self, data):
        self.sent.append(data)
        if data[7] == 0x82:  # sync read: one status packet per ID
            for i in data[12:-2]:
                params = bytes([0]) + int(self.ticks[i]).to_bytes(4, "little", signed=True)
                body = bytes([0xFF, 0xFF, 0xFD, 0, i]) + (len(params) + 3).to_bytes(2, "little") + bytes([0x55])
                body += params
                self.out += body + lf.crc16(body).to_bytes(2, "little")

    def read(self, n):
        d, self.out = self.out[:n], self.out[n:]
        return d


def test_dxl_motors_sync_read_and_write():
    ticks = {11: 3123, 12: 704, 13: 3034, 14: 1991, 15: 3524}  # pa01 folded, read 2026-12-05
    port = FakePort(ticks)
    m = lf.DxlMotors(bus=lf.Protocol2(port))
    assert list(m.present_ticks()) == [3123, 704, 3034, 1991, 3524]
    q = lf.ticks_to_q(m.present_ticks(), lf.ROBOT_OFFSETS["team"])
    assert np.allclose(q[:4], [0.0, -2.05, 1.50, 0.62], atol=0.1)  # rest pose of the driver xacro
    assert np.allclose(m.present_current(), np.array([3123, 704, 3034, 1991, 3524]) * 0.00269)
    m.goal([2048, 2048, 2048, 2048, 2000])
    pkt = port.sent[-1]
    assert pkt[4] == 0xFE and pkt[7] == 0x83 and int.from_bytes(pkt[-2:], "little") == lf.crc16(pkt[:-2])


def test_still_span_cuts_head_and_long_tail():
    a = np.zeros((40, 4))
    a[5:25, 0] = np.linspace(0.01, 0.4, 20)  # moves on frames 5..24
    a[25:, 0] = 0.4                           # then 15 still frames
    lo, hi = lf.still_span(a, keep_head=1, keep_tail=5)
    assert lo == 4            # one still start frame kept
    assert hi == 25 + 5       # five still frames kept after the last motion


def test_still_span_never_moved():
    assert lf.still_span(np.zeros((10, 4))) == (0, 0)


def test_save_with_trim(tmp_path):
    w = lf.EpisodeWriter(tmp_path, "approach", 10.0)
    w.start()
    for k in range(30):
        q = np.array([min(k, 10) * 0.02, 0, 0, 0])
        w.add(np.zeros((8, 8, 3), np.uint8), q, q, k * 0.1)
    ep, kept = w.save(True, trim=5)
    assert kept == 16  # frames 0..10 (moving from 1) + 5 still
    meta = json.loads((ep / "meta.json").read_text())
    assert meta["frames"] == 16 and meta["raw_frames"] == 30


class FakeArm:
    def __init__(self, ticks):
        self.ticks, self.calls = np.array(ticks), []

    def present_ticks(self):
        return self.ticks.copy()

    def profile(self, acc, vel):
        self.calls.append(("profile", acc, vel))

    def goal(self, ticks):
        self.calls.append(("goal", list(ticks)))

    def torque(self, on):
        self.calls.append(("torque", on))


def test_leader_goto_holds_then_moves_and_free():
    arm = FakeArm([1897, 705, 3037, 2493, 2596])  # pa10 folded
    off = lf.ROBOT_OFFSETS["mine"]
    lf.handle_leader_command(arm, off, lf.CMD_GOTO.pack(b"GOTO", *lf.START_POSE))
    kinds = [c[0] for c in arm.calls]
    assert kinds == ["profile", "goal", "torque", "goal"]  # hold present pose before torque on, then move
    assert arm.calls[1][1] == [1897, 705, 3037, 2493, 2596]
    goal = arm.calls[3][1]
    assert np.allclose(lf.ticks_to_q(goal, off)[:4], lf.START_POSE, atol=2e-3) and goal[4] == 2596  # gripper kept
    lf.handle_leader_command(arm, off, b"FREE")
    assert arm.calls[-1] == ("torque", False)


def test_leader_start_pose_uses_change_from_launch():
    f_init = np.array([0.078, -2.06, 1.513, 0.646])   # pa01 folded (team offsets)
    l_init = np.array([-0.232, -2.06, 1.517, 0.683])  # pa10 folded, reads differently in the same pose
    pose = np.array(lf.START_POSE)
    lp = lf.leader_start_pose(pose, f_init, l_init)
    assert np.allclose(lp - l_init, pose - f_init)    # same change on both arms


def test_pair_save_load(tmp_path):
    path = tmp_path / "pair.json"
    assert lf.load_pair(path) is None
    lf.save_pair(np.array([0.31, 0.0, -0.02, -0.04, 9.9]), path, follower_robot="team")
    assert np.allclose(lf.load_pair(path), [0.31, 0.0, -0.02, -0.04])  # joints 1-4 only


def test_move_to_holds_then_moves():
    arm = FakeArm([3123, 704, 3034, 1991, 3524])
    off = lf.ROBOT_OFFSETS["team"]
    q = lf.move_to(arm, off, np.array(lf.START_POSE), lf.ROBOT_LIMITS["team"])
    assert [c[0] for c in arm.calls] == ["profile", "goal", "torque", "goal"]
    assert np.allclose(q[:4], lf.START_POSE, atol=2e-3) and arm.calls[-1][1][4] == 3524


def test_both_to_sends_leader_pose_minus_pair():
    class Rx:
        sent = []

        def send(self, data):
            self.sent.append(data)

    class A:
        robot = "team"

    fol = object.__new__(lf.Follower)
    fol.a, fol.rx, fol.offsets, fol.log = A(), Rx(), lf.ROBOT_OFFSETS["team"], []
    fol.cr = FakeArm([3123, 704, 3034, 1991, 3524])
    fol.pair = np.array([0.002, 0.011, -0.035, 0.0])
    fol.limits = lf.pair_limits(fol.pair, "team", "mine")
    fol.both_to(np.array(lf.REST_POSE), "rest pose")
    leader_goal = np.array(lf.CMD_GOTO.unpack(fol.rx.sent[-1])[1:])
    assert np.allclose(leader_goal, np.array(lf.REST_POSE) - fol.pair, atol=1e-6)
    assert np.allclose(fol.target[:4], lf.REST_POSE, atol=2e-3) and fol.leader_held and not fol.following


def test_m_frees_held_leader():
    class Rx:
        sent = []
        q = np.array([0.0, -1.0, 0.7, 0.3, 0.02])

        def send(self, data):
            self.sent.append(data)

        def fresh(self, age):
            return True

    class A:
        robot = "team"

    fol = object.__new__(lf.Follower)
    fol.a, fol.rx, fol.offsets, fol.log = A(), Rx(), lf.ROBOT_OFFSETS["team"], []
    fol.cr = FakeArm([3123, 704, 3034, 1991, 3524])
    fol.pair, fol.l_init = np.zeros(4), np.zeros(5)
    fol.limits = lf.ROBOT_LIMITS["team"]
    fol.recording = fol.following = False
    fol.leader_held = True  # left held by x / b
    fol.command("m")
    assert fol.rx.sent[-1] == b"FREE" and not fol.leader_held
    assert np.allclose(fol.target[:4], Rx.q[:4], atol=2e-3)


def test_pair_limits_follow_the_leader(tmp_path):
    d = np.array([0.002, 0.011, -0.035, 0.0])
    lo, hi = lf.pair_limits(d, "team", "mine")
    llo, lhi = lf.ROBOT_LIMITS["mine"]
    assert np.allclose(lo, llo + d) and np.allclose(hi, lhi + d)   # leader range in follower joint values
    assert np.isclose(lo[3], -1.30) and np.isclose(hi[3], np.pi * 0.65)  # wrist: same as the leader
    path = tmp_path / "pair.json"
    lf.save_pair(d, path, "team", "mine")
    llo2, lhi2 = lf.load_pair_limits(path)
    assert np.allclose(llo2, lo) and np.allclose(lhi2, hi)
