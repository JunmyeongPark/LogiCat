"""IK teacher used for the Isaac can dataset (sim/can_teacher_ik.py): IK/FK round trip, joint limits, reach."""
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
import can_teacher_ik as t  # noqa: E402


def test_ik_fk_round_trip():
    for r in np.linspace(.12, .30, 7):
        for z in np.linspace(.07, .20, 5):
            for pitch in np.linspace(.3, 1.0, 4):
                q, c = t.ik(r, z, pitch)
                if abs(c) > .97:
                    continue
                assert np.allclose(t.fk(*q), (r, z, pitch), atol=1e-9)


def test_teacher_trajectory_stays_in_limits_and_reach():
    rng = np.random.default_rng(0)
    for _ in range(50):
        r = rng.uniform(.225, .285)
        bearing = rng.uniform(-.38, .38)
        can_xy = np.array([t.J1_X + r * math.cos(bearing), r * math.sin(bearing)])
        start = t.PICK_VIEW_POSE + rng.normal(0, [.03, .02, .02, .02])
        teacher = t.Teacher(start, can_xy, rng)
        traj = np.array([teacher.target(k / 10) for k in range(int(teacher.duration * 10) + 1)])
        assert np.all(traj[:, :4] >= t.LIMITS[:, 0] - 1e-9) and np.all(traj[:, :4] <= t.LIMITS[:, 1] + 1e-9)
        assert teacher.worst_cos < .97, "target out of reach"
        assert abs(traj[-1, 0] - bearing) < .05  # joint1 turns toward the can
        assert traj[0, 4] == t.GRIP_CLOSED and traj[-1, 4] == t.GRIP_CLOSED


def test_grasp_point_reaches_the_can_axis():
    teacher = t.Teacher(t.PICK_VIEW_POSE, np.array([t.J1_X + .25, 0.]), np.random.default_rng(1))
    tc = sum(d for _, d in teacher.PHASES[:2])  # end of the approach
    q = teacher.target(tc)
    r, z, _ = t.fk(*q[1:4])
    assert abs(r - (.25 + .004)) < 1e-6 and abs(z - teacher.z_grasp) < 1e-6


def test_sim_gripper_follows_measured_jaw_width():
    from can_teacher_ik import GRIP_CLOSED, GRIP_OPEN, grip_cmd_to_sim, grip_sim_to_cmd
    width = lambda q: 2000 * q + 35.5  # URDF finger geometry, mm
    assert abs(width(grip_cmd_to_sim(GRIP_CLOSED)) - 16) < 1e-6
    assert abs(width(grip_cmd_to_sim(0.012)) - 65.25) < 1e-6  # real jaw is wider than the URDF line (59.5 mm)
    assert abs(width(grip_cmd_to_sim(GRIP_OPEN)) - 73) < 1e-6
    assert GRIP_CLOSED <= grip_cmd_to_sim(GRIP_OPEN) <= GRIP_OPEN  # stays inside the sim joint limits
    for cmd in (-0.010, -0.004, 0.0068, 0.012, 0.0145):
        assert abs(grip_sim_to_cmd(grip_cmd_to_sim(cmd)) - cmd) < 1e-9


def test_asset_table_matches_files_and_weights():
    from can_teacher_ik import OBJECTS
    root = Path(__file__).resolve().parents[1] / 'sim' / 'assets'
    weights = (root / 'weights.txt').read_text()
    for name, o in OBJECTS.items():
        assert all((root / u).is_file() for u in o['usd']), name
        assert o['cls'] in ('can', 'bottle', 'carton')
        assert f"{round(o['mass'] * 1000)} g" in weights
