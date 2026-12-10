# Ported unchanged from logicat_executor/test/test_arm_ik.py (arm_ik.py moved into logicat_control).
import math

import numpy as np

from logicat_control import arm_ik


def test_fk_ik_round_trip():
    for r, z, p in [(0.27, 0.09, 0.6), (0.22, 0.05, 0.9), (0.33, 0.25, 0.0)]:
        q, c = arm_ik.ik(r, z, p)
        assert abs(c) <= 1.0
        assert np.allclose(arm_ik.fk(*q), (r, z, p), atol=1e-6)


def test_pick_in_front_reachable_and_ends_at_grasp():
    plan = arm_ik.plan_pick(0.19, 0.0, 0.094)       # can 0.134 m x 0.7, centre of the pick view
    assert plan is not None
    r, z, p = arm_ik.fk(*plan['down'][-1][1:])
    assert math.isclose(r, 0.19 - arm_ik.J1_X + 0.004, abs_tol=1e-6) and math.isclose(z, 0.094, abs_tol=1e-6)
    for q in plan['down'] + plan['up']:
        assert np.all(q >= arm_ik.LIMITS[:, 0]) and np.all(q <= arm_ik.LIMITS[:, 1])


def test_limits_inside_team_and_mine():
    team = np.array([[-1.52, 1.52], [-1.79, 1.57], [-1.08, math.pi / 2], [-0.567, 2.083]])
    mine = np.array([[-math.pi * .9, math.pi * .9], [-math.pi * .68, math.pi / 2], [-1.08, math.pi / 2],
                     [-1.30, math.pi * .65]])           # 07e77e4, wrist D435
    for table in (team, mine):
        assert np.all(arm_ik.LIMITS[:, 0] >= table[:, 0]) and np.all(arm_ik.LIMITS[:, 1] <= table[:, 1])
    q = arm_ik.PICK_VIEW_POSE
    assert np.all(q >= arm_ik.LIMITS[:, 0]) and np.all(q <= arm_ik.LIMITS[:, 1])


def test_pick_out_of_reach_is_refused():
    assert arm_ik.plan_pick(0.45, 0.0, 0.09) is None   # F20


def test_place_bin_and_floor():
    assert arm_ik.plan_place(0.25, 0.0, 0.25) is not None   # bin_distance 0.25, opening ~0.25 m high
    assert arm_ik.plan_place(0.20, 0.0, 0.104) is not None  # floor put-down
