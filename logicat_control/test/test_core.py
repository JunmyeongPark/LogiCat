"""S3: ControlCore with the virtual robot (dead time 63 ms, time constant 40 ms, gain 0.99), 50 Hz."""
import math

import pytest

from logicat_control import core as C
from logicat_control.core import ControlCore, Inputs, Params, TrackGoalData
from logicat_control.lateral_controller import wrap
from logicat_control.robot_state import Pose2D, RobotState
from virtual_robot import VirtualRobot, arc, arc_path, join, s_path, straight

DT = 0.02


class Run:
    """Core + virtual robot. Goals and disturbances are given per tick."""

    def __init__(self, robot=None, params=None):
        self.core = ControlCore(params or Params())
        self.robot = robot or VirtualRobot()
        self.k = 0
        self.cmds, self.status, self.states = [], [], []
        self.stale_from = None          # pose stamp frozen from this time on (None = fresh)
        self.frozen = None

    def now(self):
        return self.k * DT

    def tick(self, goals=(), estop=False):
        now, r = self.now(), self.robot
        if self.stale_from is not None and now >= self.stale_from:
            if self.frozen is None:
                self.frozen = Pose2D(r.x, r.y, r.yaw, now)
            pose = self.frozen
        else:
            self.frozen = None
            pose = Pose2D(r.x, r.y, r.yaw, now)
        out = self.core.tick(now, RobotState(pose=pose), Inputs(track_goals=list(goals), estop=estop))
        if out.cmd is not None:
            r.command(now, *out.cmd)
        self.cmds.append(out.cmd)
        self.status += [(self.k, s) for s in out.track_status]
        self.states.append(self.core.track_state)
        self.k += 1
        r.advance(self.k * DT)
        return out

    def until_end(self, goal_id, t_max=60.0):
        while self.now() < t_max:
            self.tick()
            end = [s for _, s in self.status if s.id == goal_id and s.state != C.RUNNING]
            if end:
                for _ in range(10):          # let the robot settle (and the zero commands go out)
                    self.tick()
                return end[0]
        raise AssertionError(f'goal {goal_id} did not end in {t_max} s')

    def end_states(self, goal_id):
        return [s.state for _, s in self.status if s.id == goal_id and s.state != C.RUNNING]


def dist(r, p):
    return math.hypot(r.x - p[0], r.y - p[1])


def test_normal_reaches_end_within_normal_tolerance():
    path = s_path()
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, path, 'map')])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.mode == C.MODE_NORMAL
    assert dist(run.robot, path[-1]) < 0.25
    assert abs(wrap(path[-1][2] - run.robot.yaw)) < 0.25
    assert 'APPROACH' not in run.states and 'TURN' not in run.states


def test_normal_turns_to_end_heading_when_off():
    """Position within 0.25 m but the last pose's heading 0.8 rad off: ALIGN to within 0.25 rad."""
    path = straight(1.0)
    path[-1] = (path[-1][0], path[-1][1], 0.8)
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, path, 'map')])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED
    assert 'ALIGN' in run.states
    assert dist(run.robot, path[-1]) < 0.25
    assert abs(wrap(0.8 - run.robot.yaw)) < 0.25


def test_start_turn_in_place():
    run = Run(VirtualRobot(0.0, 0.0, 1.5))        # path straight ahead along +x, robot facing +y
    run.tick([TrackGoalData(1, C.NORMAL, straight(1.0), 'map')])
    assert run.core.track_state == 'TURN'
    assert run.cmds[-1][0] == 0.0 and run.cmds[-1][1] < 0
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and 'TRACK' in run.states


@pytest.mark.parametrize('end_yaw_off', [0.0, 0.2])
def test_approach_switch_and_precise_end(end_yaw_off):
    path = join(straight(0.8), arc(0.6, 0.6, *straight(0.8)[-1]))
    path[-1] = (path[-1][0], path[-1][1], path[-1][2] + end_yaw_off)
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, path, 'map', approach_distance=0.30, precise_end=True)])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED
    modes = [s.mode for _, s in run.status if s.id == 1]
    assert C.MODE_NORMAL in modes and C.MODE_APPROACH in modes
    assert modes[-1] == C.MODE_APPROACH
    first_app = next(k for k, s in run.status if s.id == 1 and s.mode == C.MODE_APPROACH)
    rem = [s.remaining for k, s in run.status if s.id == 1 and k < first_app]
    assert min(rem) > 0.30 - 0.05                 # switched at about 0.30 m left
    assert dist(run.robot, path[-1]) < 0.02
    assert abs(wrap(path[-1][2] - run.robot.yaw)) < 0.05
    # APPROACH speed 0.04 m/s
    k_app = first_app + 10
    assert all(abs(c[0]) <= 0.04 + 1e-9 for c in run.cmds[k_app:] if c is not None)


def test_normal_without_precise_uses_normal_tolerance():
    path = arc_path()
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, path, 'map')])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED
    d = dist(run.robot, path[-1])
    assert 0.02 < d < 0.25                         # stopped as soon as within 0.25 m (team general_goal_checker)
    assert abs(wrap(path[-1][2] - run.robot.yaw)) < 0.25


def test_reverse_backs_along_path():
    # path behind the robot, poses facing +x (the way the robot faces while backing up)
    back = [(x, y, 0.0) for x, y, _ in join(straight(0.5, yaw=math.pi), arc(0.5, -0.5, -0.5, 0.0, math.pi))]
    run = Run()
    run.tick([TrackGoalData(1, C.REVERSE, back, 'map')])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.mode == C.MODE_REVERSE
    assert dist(run.robot, back[-1]) < 0.03
    vs = [c[0] for c in run.cmds if c is not None and c != (0.0, 0.0)]
    assert vs and all(v <= 0.0 for v in vs) and min(vs) >= -0.05 - 1e-9
    assert 'TURN' not in run.states
    assert max(abs(s.lateral_error) for _, s in run.status if s.id == 1) < 0.05


@pytest.mark.parametrize('distance', [0.30, -0.20])
def test_straight(distance):
    run = Run(VirtualRobot(1.0, 2.0, 0.5))
    run.tick([TrackGoalData(1, C.STRAIGHT, distance=distance)])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.mode == C.MODE_STRAIGHT
    r = run.robot
    along = (r.x - 1.0) * math.cos(0.5) + (r.y - 2.0) * math.sin(0.5)
    assert abs(along - distance) < 0.01
    assert abs(wrap(r.yaw - 0.5)) < 0.02


@pytest.mark.parametrize('angle', [math.pi / 2, -0.6, math.pi])
def test_spin(angle):
    run = Run(VirtualRobot(0.0, 0.0, 0.3))
    run.tick([TrackGoalData(1, C.SPIN, angle=angle)])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.mode == C.MODE_SPIN
    assert abs(wrap(run.robot.yaw - (0.3 + angle))) < 0.05
    assert math.hypot(run.robot.x, run.robot.y) < 1e-6


def stop_case(**kw):
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, straight(2.0), 'map')])
    for _ in range(100):
        run.tick()
    assert run.core.track_state == 'TRACK'
    return run


def check_stopped(run, k0):
    """Exactly 5 zero commands from tick k0, then nothing."""
    after = run.cmds[k0:]
    assert after[:5] == [(0.0, 0.0)] * 5
    assert all(c is None for c in after[5:])


def test_stop_cancels_and_sends_zero():
    run = stop_case()
    k0 = run.k
    run.tick([TrackGoalData(2, C.STOP)])
    for _ in range(20):
        run.tick()
    assert run.end_states(1) == [C.CANCELED]
    assert run.end_states(2) == [C.SUCCEEDED]
    check_stopped(run, k0)
    assert run.core.track_state == 'IDLE'


def test_estop_cancels():
    run = stop_case()
    k0 = run.k
    run.tick(estop=True)
    for _ in range(20):
        run.tick()
    assert run.end_states(1) == [C.CANCELED]
    assert [s.detail for _, s in run.status if s.id == 1][-1] == 'estop'
    check_stopped(run, k0)


def test_new_goal_replaces_old_and_carries_on():
    path = straight(2.0)
    run = stop_case()
    idx_before = run.core.job.lat.idx
    out = run.tick([TrackGoalData(2, C.NORMAL, path, 'map')])
    states = [(s.id, s.state) for s in out.track_status]
    assert (1, C.CANCELED) in states and (2, C.RUNNING) in states
    assert run.core.track_state == 'TRACK'          # no new start turn
    assert run.core.job.lat.idx >= idx_before > 20  # carried on from the closest point
    assert out.cmd[0] > 0.1                         # still driving, no stop in between
    end = run.until_end(2)
    assert end.state == C.SUCCEEDED
    assert run.end_states(1) == [C.CANCELED]


def test_stale_pose_waits_then_continues():
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, straight(1.5), 'map')])
    for _ in range(100):
        run.tick()
    run.stale_from = run.now()
    k0 = run.k
    for _ in range(75):                             # 1.5 s without a fresh pose
        run.tick()
    k_stale = k0 + int(0.5 / DT) + 2                # after data_timeout 0.5 s
    assert all(c == (0.0, 0.0) for c in run.cmds[k_stale:run.k])
    assert run.end_states(1) == []                  # no failure
    running = [s for k, s in run.status if k >= k_stale and s.id == 1]
    assert running and all(s.state == C.RUNNING and not s.commanding for s in running)
    run.stale_from = None
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED


def test_no_pose_at_start_waits():
    core = ControlCore()
    out = core.tick(0.0, RobotState(pose=None), Inputs(track_goals=[TrackGoalData(1, C.NORMAL, straight(1.0))]))
    assert out.cmd == (0.0, 0.0) and out.track_status[-1].state == C.RUNNING


def test_pushed_off_path_fails_106():
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, straight(2.0), 'map')])
    for _ in range(100):
        run.tick()
    run.robot.y += 0.25
    run.tick()
    end = [s for _, s in run.status if s.id == 1 and s.state != C.RUNNING]
    assert end and end[0].state == C.FAILED and end[0].error_code == C.ERROR_OFF_PATH
    k0 = run.k - 1
    for _ in range(10):
        run.tick()
    check_stopped(run, k0)


def test_empty_path_fails_103():
    run = Run()
    out = run.tick([TrackGoalData(1, C.NORMAL, [], 'map')])
    assert out.track_status[-1].state == C.FAILED and out.track_status[-1].error_code == C.ERROR_INVALID_PATH
    out = run.tick([TrackGoalData(2, C.NORMAL, straight(1.0), 'odom')])
    assert out.track_status[-1].error_code == C.ERROR_INVALID_PATH


def test_nothing_sent_when_idle():
    run = Run()
    for _ in range(20):
        run.tick()
    assert all(c is None for c in run.cmds)
    run.tick([TrackGoalData(1, C.SPIN, angle=0.5)])
    run.until_end(1)
    for _ in range(20):
        run.tick()
    assert run.cmds[-1] is None
    zeros_at_end = 0
    for c in reversed(run.cmds):
        if c is None:
            continue
        if c != (0.0, 0.0):
            break
        zeros_at_end += 1
    assert zeros_at_end == 5


def test_running_status_rate_10hz():
    run = Run()
    run.tick([TrackGoalData(1, C.NORMAL, straight(2.0), 'map')])
    for _ in range(149):
        run.tick()
    running = [k for k, s in run.status if s.id == 1 and s.state == C.RUNNING]
    assert 29 <= len(running) <= 31                 # 3 s at 10 Hz
    gaps = {b - a for a, b in zip(running, running[1:])}
    assert gaps == {5}


def test_progress_and_budget_checks_off_by_default_but_work():
    p = Params()
    assert p.progress.progress_time == 0.0 and p.progress.time_budget_base == 0.0
    # no progress: robot blocked (never moves)
    p.progress.progress_time = 1.0
    core = ControlCore(p)
    pose = Pose2D(0.0, 0.0, 0.0, 0.0)
    codes = []
    for k in range(200):
        pose.stamp = k * DT
        out = core.tick(k * DT, RobotState(pose=pose),
                        Inputs(track_goals=[TrackGoalData(1, C.NORMAL, straight(1.0))] if k == 0 else []))
        codes += [s.error_code for s in out.track_status if s.state == C.FAILED]
    assert codes == [C.ERROR_NO_PROGRESS]
    # time budget
    p = Params()
    p.progress.time_budget_base, p.progress.time_budget_factor = 0.5, 0.0
    run = Run(params=p)
    run.tick([TrackGoalData(1, C.NORMAL, straight(1.0), 'map')])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.error_code == C.ERROR_TIMEOUT


def test_accel_limit():
    p = Params()
    p.longitudinal.max_accel = 0.5
    run = Run(params=p)
    run.tick([TrackGoalData(1, C.STRAIGHT, distance=0.3)])
    for _ in range(5):
        run.tick()
    vs = [c[0] for c in run.cmds]
    assert all(b - a <= 0.5 * DT + 1e-12 for a, b in zip([0.0] + vs, vs))
