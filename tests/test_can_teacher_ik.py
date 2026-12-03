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
