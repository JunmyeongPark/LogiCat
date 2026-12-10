"""S2: lateral_controller + longitudinal_controller give the same (v, w) as pp_controller.PurePursuit.step.

Robot poses are recorded once per case by driving the virtual robot (identified dynamics) with pp_controller and a
little pose noise; the same pose sequence then goes into a fresh pp_controller and into our modules (and into the
whole ControlCore), acceleration limit off. Includes the start turn in place (start heading 70 deg off the path).
"""
import importlib.util
import math
import os

import numpy as np
import pytest

from logicat_control.core import NORMAL, ControlCore, Inputs, Params, TrackGoalData
from logicat_control.goal_checker import GoalChecker, GoalParams
from logicat_control.lateral_controller import LateralController, LateralParams, resample
from logicat_control.longitudinal_controller import LongitudinalController, LongitudinalParams
from logicat_control.robot_state import Pose2D, RobotState
from virtual_robot import VirtualRobot, arc_path, s_path, straight

PP_PATH = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', 'yawcomp_localization_kit', 'tools',
                       'pp_controller.py')
if not os.path.exists(PP_PATH):
    pytest.skip(f'pp_controller.py not found at {PP_PATH}', allow_module_level=True)
_spec = importlib.util.spec_from_file_location('pp_controller', PP_PATH)
pp_controller = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pp_controller)

TOL = 1e-9
GOAL_TOL = 0.03                          # pp_controller's own goal_tol
PATHS = {'straight': straight(1.5), 'arc': arc_path(), 's': s_path()}
CASES = [  # (path, start heading offset [rad], speed, lookahead mode)
    ('straight', 0.0, 0.20, 'fixed'),
    ('straight', 1.2, 0.20, 'fixed'),    # start turn in place
    ('straight', -1.0, 0.08, 'fixed'),
    ('arc', 0.0, 0.20, 'fixed'),
    ('arc', 0.0, 0.08, 'curv'),
    ('s', 0.0, 0.20, 'fixed'),
    ('s', 0.9, 0.20, 'curv'),            # start turn in place
    ('s', 0.0, 0.08, 'fixed'),
]


def record(poses_path, yaw_off, v, mode, seed=1):
    """Drive the virtual robot with pp_controller at 50 Hz; returns the noisy poses it was given."""
    rng = np.random.default_rng(seed)
    xy = resample(np.array([p[:2] for p in poses_path]))
    pp = pp_controller.PurePursuit(xy, pp_controller.PPParams(v=v, mode=mode))
    x0, y0, h0 = poses_path[0]
    robot = VirtualRobot(x0, y0, h0 + yaw_off)
    out = []
    for k in range(3000):
        t = k * 0.02
        pose = (robot.x + rng.normal(0, 0.002), robot.y + rng.normal(0, 0.002), robot.yaw + rng.normal(0, 0.005))
        if k == 0:
            pose = (robot.x, robot.y, robot.yaw)
        out.append(pose)
        cmd = pp.step(*pose)
        if pp.done:
            break
        robot.command(t, *cmd)
        robot.advance(t + 0.02)
    assert pp.done, 'recording did not reach the path end'
    return xy, out


@pytest.mark.parametrize('name,yaw_off,v,mode', CASES)
def test_modules_match_pp_controller(name, yaw_off, v, mode):
    xy, poses = record(PATHS[name], yaw_off, v, mode)
    pp = pp_controller.PurePursuit(xy, pp_controller.PPParams(v=v, mode=mode))
    lat = LateralController(xy, LateralParams(mode=mode))
    lon = LongitudinalController(LongitudinalParams(v_normal=v, max_accel=0.0, max_ang_accel=0.0))
    gc = GoalChecker(GoalParams(xy_tolerance=GOAL_TOL))
    turn_allowed, turned = True, False
    for x, y, yaw in poses:
        ref = pp.step(x, y, yaw)
        lat.update(x, y, yaw)
        done = gc.position_reached(lat.dist_end(x, y), lat.idx, lat.n, GOAL_TOL)
        if done:
            got = (0.0, 0.0)
        else:
            w = lat.start_turn() if turn_allowed else None
            if w is not None:
                got, turned = (0.0, w), True
            else:
                turn_allowed = False
                v_cmd = lon.speed('normal', lat.remaining())
                got = lon.wheel_limit(v_cmd, lat.omega(v_cmd))
                got = lon.limit_accel(*got, 0.02)
        assert done == pp.done
        assert abs(got[0] - ref[0]) < TOL and abs(got[1] - ref[1]) < TOL, (got, ref)
        assert lat.idx == pp.idx
        if done:
            break
    assert pp.done
    assert turned == (abs(yaw_off) > math.radians(45))


@pytest.mark.parametrize('name,yaw_off,v,mode', CASES)
def test_core_matches_pp_controller(name, yaw_off, v, mode):
    """The whole ControlCore (TURN -> TRACK, NORMAL) gives the same commands up to the path end."""
    xy, poses = record(PATHS[name], yaw_off, v, mode)
    pp = pp_controller.PurePursuit(xy, pp_controller.PPParams(v=v, mode=mode))
    p = Params()
    p.lateral.mode = mode
    p.longitudinal.v_normal = v
    p.longitudinal.max_accel = p.longitudinal.max_ang_accel = 0.0
    p.goal.xy_tolerance, p.goal.yaw_tolerance = GOAL_TOL, math.pi
    core = ControlCore(p)
    goal = TrackGoalData(id=1, mode=NORMAL, path=PATHS[name], frame='map')
    for k, (x, y, yaw) in enumerate(poses):
        now = k * 0.02
        ref = pp.step(x, y, yaw)
        out = core.tick(now, RobotState(pose=Pose2D(x, y, yaw, now)), Inputs(track_goals=[goal] if k == 0 else []))
        if pp.done:
            assert core.track_state == 'IDLE' and out.cmd == (0.0, 0.0)
            assert out.track_status[-1].state == 1      # SUCCEEDED
            break
        assert out.cmd is not None
        assert abs(out.cmd[0] - ref[0]) < TOL and abs(out.cmd[1] - ref[1]) < TOL, (k, out.cmd, ref)
    assert pp.done
