"""Control state machines without ROS: control_master fills RobotState and Inputs and calls tick() at 50 Hz.

Base (TrackGoal), one motion at a time:
  IDLE   nothing is sent (after the 5 zero commands that end every motion)
  TURN   NORMAL start: turn in place while the carrot is more than 45 deg off, until within 8 deg -> TRACK
  TRACK  lateral_controller + longitudinal_controller (NORMAL, APPROACH, REVERSE); NORMAL switches itself to
         APPROACH with approach_distance of path left. Path end (goal_checker) -> ALIGN or done
  ALIGN  turn in place to the last pose's heading (NORMAL 0.25 rad, APPROACH / precise_end 0.05 rad)
  MOVE   STRAIGHT (+- distance along the start heading), SPIN (angle in place)
  any    STOP, /estop: CANCELED; a new TrackGoal: the running one CANCELED, the new one carries on from the
         closest path point (no start turn when the robot was already driving a path); failure: FAILED.
         Every end sends a zero command 5 times.
  A stale pose (older than data_timeout) does not fail: zero command, wait until it is fresh again.
Arm (ArmGoal) runs in parallel in arm_controller; STOP and /estop cancel it, a new ArmGoal replaces it.
Status: RUNNING at status_rate (10 Hz) while a goal runs, the end state once.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from logicat_control.arm_controller import STOP as ARM_STOP
from logicat_control.arm_controller import ArmController, ArmParams
from logicat_control.goal_checker import GoalChecker, GoalParams
from logicat_control.gripper_controller import GripperController, GripperParams
from logicat_control.lateral_controller import STEP, LateralController, LateralParams, resample, wrap
from logicat_control.longitudinal_controller import LongitudinalController, LongitudinalParams
from logicat_control.progress_checker import ProgressChecker, ProgressParams

# TrackGoal.msg modes
NORMAL, REVERSE, STRAIGHT, SPIN, STOP = 0, 1, 2, 3, 4
# TrackStatus.msg / ArmStatus.msg states
RUNNING, SUCCEEDED, FAILED, CANCELED = 0, 1, 2, 3
# TrackStatus.msg modes
MODE_NONE, MODE_NORMAL, MODE_APPROACH, MODE_REVERSE, MODE_STRAIGHT, MODE_SPIN = 0, 1, 2, 3, 4, 5
# TrackStatus.msg error codes
ERROR_NONE, ERROR_UNKNOWN, ERROR_TF, ERROR_INVALID_PATH = 0, 100, 102, 103
ERROR_NO_PROGRESS, ERROR_OFF_PATH, ERROR_TIMEOUT = 105, 106, 107

STATE_NAMES = {RUNNING: 'RUNNING', SUCCEEDED: 'SUCCEEDED', FAILED: 'FAILED', CANCELED: 'CANCELED'}


@dataclass
class CoreParams:
    rate: float = 50.0             # Hz tick
    data_timeout: float = 0.5      # s: an older pose is stale -> zero command and wait (no failure)
    status_rate: float = 10.0      # Hz RUNNING status
    zero_count: int = 5            # zero commands at the end of a motion
    map_frame: str = 'map'         # TrackGoal paths must be in this frame ('' is taken as this frame)
    carry_on_distance: float = 0.05    # a path whose closest point is further along than this: no start turn
    straight_tolerance: float = 0.005  # m: STRAIGHT done
    straight_heading_gain: float = 1.0  # rad/s per rad: keep the start heading while going straight, 0 = off
    straight_w_max: float = 0.3    # rad/s for that heading hold
    spin_tolerance: float = 0.03   # rad: SPIN done
    spin_w_min: float = 0.12       # rad/s near the end of a SPIN
    spin_gain: float = 1.5         # rad/s per rad left


@dataclass
class Params:
    core: CoreParams = field(default_factory=CoreParams)
    lateral: LateralParams = field(default_factory=LateralParams)
    longitudinal: LongitudinalParams = field(default_factory=LongitudinalParams)
    goal: GoalParams = field(default_factory=GoalParams)
    progress: ProgressParams = field(default_factory=ProgressParams)
    arm: ArmParams = field(default_factory=ArmParams)
    gripper: GripperParams = field(default_factory=GripperParams)


@dataclass
class TrackGoalData:
    id: int
    mode: int
    path: list = field(default_factory=list)   # [(x, y, yaw)] poses
    frame: str = ''                            # frame of the path
    approach_distance: float = 0.0
    precise_end: bool = False
    distance: float = 0.0
    angle: float = 0.0


@dataclass
class Inputs:
    track_goals: list = field(default_factory=list)    # TrackGoalData, in arrival order
    arm_goals: list = field(default_factory=list)      # ArmGoalData
    estop: bool = False
    traj_results: list = field(default_factory=list)   # TrajResult


@dataclass
class TrackStatusData:
    id: int
    state: int
    mode: int = MODE_NONE
    error_code: int = ERROR_NONE
    detail: str = ''
    remaining: float = 0.0
    lateral_error: float = 0.0
    commanding: bool = False


@dataclass
class ArmStatusData:
    id: int
    state: int
    phase: str = ''
    holding: bool = False
    gripper_position: float = math.nan
    fault_code: str = ''
    fault_detail: str = ''


@dataclass
class Outputs:
    cmd: tuple = None                                   # (v, w) to send, None = send nothing
    track_status: list = field(default_factory=list)    # TrackStatusData
    arm_status: list = field(default_factory=list)      # ArmStatusData
    traj_requests: list = field(default_factory=list)   # TrajRequest
    traj_cancels: list = field(default_factory=list)    # request ids


class TrackJob:
    """One TrackGoal being executed."""

    def __init__(self, goal):
        self.goal = goal
        self.state = None          # TURN / TRACK / ALIGN / MOVE, set by _init_job()
        self.path_mode = {NORMAL: 'normal', REVERSE: 'reverse'}.get(goal.mode)
        self.initialized = False
        self.lat = None
        self.goal_yaw = 0.0
        self.xy_tol = self.yaw_tol = None
        self.remaining = 0.0
        self.lateral_error = 0.0
        self.commanding = False
        self.status_mode = {NORMAL: MODE_NORMAL, REVERSE: MODE_REVERSE, STRAIGHT: MODE_STRAIGHT,
                            SPIN: MODE_SPIN}.get(goal.mode, MODE_NONE)


class ControlCore:
    def __init__(self, params=None):
        self.p = params or Params()
        self.goal_checker = GoalChecker(self.p.goal)
        self.lon = LongitudinalController(self.p.longitudinal)
        self.progress = ProgressChecker(self.p.progress)
        self.gripper = GripperController(self.p.gripper)
        self.arm = ArmController(self.p.arm, self.gripper)
        self.job = None
        self.zero_left = 0
        self.last_now = None
        self.track_status_t = -math.inf
        self.arm_status_t = -math.inf
        self.arm_reported = True   # end state of the current arm goal already published

    @property
    def track_state(self):
        """'IDLE' or the running job's state (for tests and logs)."""
        if self.job is None:
            return 'IDLE'
        return self.job.state or 'WAIT'

    # ---- tick ---------------------------------------------------------------------------------------------------
    def tick(self, now, robot, inputs):
        out = Outputs()
        dt = 1.0 / self.p.core.rate if self.last_now is None else min(max(now - self.last_now, 0.0), 0.5)
        self.last_now = now
        if inputs.estop:
            self._end_track(out, CANCELED, ERROR_NONE, 'estop')
            self.zero_left = self.p.core.zero_count
            out.traj_cancels += self._cancel_arm(out, robot, 'estop')
        for g in inputs.track_goals:
            self._on_track_goal(out, g, now)
        for g in inputs.arm_goals:
            self._on_arm_goal(out, g, now, robot)
        self._track_step(out, now, dt, robot)
        self._arm_step(out, now, robot, inputs.traj_results)
        return out

    def on_error(self, robot, detail):
        """The master hit an unexpected error: end everything (FAILED), zero command. Returns Outputs."""
        out = Outputs(cmd=(0.0, 0.0))
        self._end_track(out, FAILED, ERROR_UNKNOWN, detail)
        self.zero_left = self.p.core.zero_count
        if self.arm.busy:
            out.traj_cancels += self.arm.cancel(detail)
            self.arm.result = ('FAILED', 'F90', detail)
            self._report_arm_end(out, robot)
        return out

    # ---- base ---------------------------------------------------------------------------------------------------
    def _status(self, out, job, state, code=ERROR_NONE, detail=''):
        out.track_status.append(TrackStatusData(
            id=job.goal.id, state=state, mode=job.status_mode, error_code=code, detail=detail,
            remaining=float(job.remaining), lateral_error=float(job.lateral_error),
            commanding=bool(job.commanding and state == RUNNING)))

    def _end_track(self, out, state, code=ERROR_NONE, detail=''):
        """End the running job (if any): end status once, zero command zero_count times."""
        if self.job is None:
            return
        self.job.commanding = False
        self._status(out, self.job, state, code, detail)
        self.job = None
        self.zero_left = self.p.core.zero_count
        self.lon.reset()

    def _on_track_goal(self, out, g, now):
        old = self.job
        moving = old is not None and old.state == 'TRACK'
        if g.mode == STOP:
            self._end_track(out, CANCELED, ERROR_NONE, f'stopped by goal {g.id}')
            self.zero_left = self.p.core.zero_count
            out.track_status.append(TrackStatusData(id=g.id, state=SUCCEEDED, detail='stopped'))
            return
        if g.mode not in (NORMAL, REVERSE, STRAIGHT, SPIN):
            self._end_track(out, CANCELED, ERROR_NONE, f'replaced by goal {g.id}')
            out.track_status.append(TrackStatusData(id=g.id, state=FAILED, error_code=ERROR_UNKNOWN,
                                                    detail=f'unknown mode {g.mode}'))
            return
        if old is not None:            # replaced: no stop in between, the new motion carries on
            self._status(out, old, CANCELED, ERROR_NONE, f'replaced by goal {g.id}')
            self.job = None
        self.zero_left = 0
        job = TrackJob(g)
        job.carry_on = moving
        if g.mode in (NORMAL, REVERSE):
            why = None
            if len(g.path) == 0:
                why = 'empty path'
            elif g.frame not in ('', self.p.core.map_frame):
                why = f'path in frame "{g.frame}", not "{self.p.core.map_frame}"'
            if why:
                self.job = job
                self._end_track(out, FAILED, ERROR_INVALID_PATH, why)
                return
            job.xy = resample(np.array([[q[0], q[1]] for q in g.path], dtype=float))
            job.goal_yaw = float(g.path[-1][2])
            job.remaining = (len(job.xy) - 1) * STEP
        self.job = job
        self.track_status_t = -math.inf  # RUNNING right away

    def _init_job(self, job, x, y, yaw, now):
        """First fresh pose of a job: where to start on the path, which state."""
        g, c = job.goal, self.p.core
        if g.mode in (NORMAL, REVERSE):
            i0 = LateralController.nearest_index(job.xy, x, y)
            job.lat = LateralController(job.xy, self.p.lateral, start_idx=i0)
            job.xy_tol, job.yaw_tol = self.goal_checker.tolerances(job.path_mode, g.precise_end)
            turn = g.mode == NORMAL and not job.carry_on and i0 * STEP <= c.carry_on_distance
            job.state = 'TURN' if turn else 'TRACK'
            self.progress.reset(now, job.lat.remaining(), self.lon.mode_speed(job.path_mode))
        else:
            job.state = 'MOVE'
            job.x0, job.y0, job.yaw0, job.last_yaw, job.turned = x, y, yaw, yaw, 0.0
            if g.mode == STRAIGHT:
                speed = self.p.longitudinal.v_straight if g.distance >= 0 else self.p.longitudinal.v_straight_back
                self.progress.reset(now, abs(g.distance), speed)
            else:
                self.progress.reset(now, abs(g.angle), self.p.longitudinal.w_spin)
        job.initialized = True

    def _track_step(self, out, now, dt, robot):
        job, c = self.job, self.p.core
        if job is None:
            if self.zero_left > 0:
                self.zero_left -= 1
                out.cmd = (0.0, 0.0)
            return
        pose = robot.pose
        if pose is None or now - pose.stamp > c.data_timeout:
            out.cmd = (0.0, 0.0)           # stale pose: stop and wait, no failure
            job.commanding = False
            self.lon.reset()
            self.progress.pause(dt)
            self._running_status(out, now)
            return
        x, y, yaw = pose.x, pose.y, pose.yaw
        if not job.initialized:
            self._init_job(job, x, y, yaw, now)
        if job.state in ('TURN', 'TRACK'):
            cmd = self._path_step(out, job, now, dt, x, y, yaw)
        elif job.state == 'ALIGN':
            cmd = self._align_step(out, job, now, dt, yaw)
        elif job.goal.mode == STRAIGHT:
            cmd = self._straight_step(out, job, now, dt, x, y, yaw)
        else:
            cmd = self._spin_step(out, job, now, dt, yaw)
        if self.job is not job:            # ended in this step (zero command sent by the burst)
            if self.zero_left > 0:
                self.zero_left -= 1
                out.cmd = (0.0, 0.0)
            return
        out.cmd = cmd
        job.commanding = abs(cmd[0]) > 1e-9 or abs(cmd[1]) > 1e-9
        self._running_status(out, now)

    def _running_status(self, out, now):
        if now - self.track_status_t >= 1.0 / self.p.core.status_rate - 1e-6:
            self.track_status_t = now
            self._status(out, self.job, RUNNING)

    def _check_progress(self, out, job, now, lateral_error, progress):
        bad = self.progress.check(now, lateral_error, progress, job.commanding)
        if bad:
            self._end_track(out, FAILED, *bad)
            return True
        return False

    def _path_step(self, out, job, now, dt, x, y, yaw):
        g, lat, gc = job.goal, job.lat, self.goal_checker
        reverse = job.path_mode == 'reverse'
        lat.update(x, y, wrap(yaw + math.pi) if reverse else yaw)
        if job.path_mode == 'normal' and g.approach_distance > 0 and lat.remaining() <= g.approach_distance:
            job.path_mode, job.status_mode = 'approach', MODE_APPROACH
            job.xy_tol, job.yaw_tol = gc.tolerances('approach', g.precise_end)
        job.lateral_error, s = lat.error(x, y)
        job.remaining = lat.remaining()
        if gc.position_reached(lat.dist_end(x, y), lat.idx, lat.n, job.xy_tol):
            job.remaining = 0.0
            if gc.heading_reached(yaw, job.goal_yaw, job.yaw_tol):
                self._end_track(out, SUCCEEDED)
                return None
            job.state = 'ALIGN'
            return self._align_step(out, job, now, dt, yaw)
        if self._check_progress(out, job, now, job.lateral_error, s):
            return None
        if job.state == 'TURN':
            w = lat.start_turn()
            if w is not None:
                return self.lon.limit_accel(0.0, w, dt)
            job.state = 'TRACK'
        v = self.lon.speed(job.path_mode, lat.remaining())
        w = lat.omega(v)
        v, w = self.lon.wheel_limit(v, w)
        if reverse:
            v = -v
        return self.lon.limit_accel(v, w, dt)

    def _align_step(self, out, job, now, dt, yaw):
        gc = self.goal_checker
        if gc.heading_reached(yaw, job.goal_yaw, job.yaw_tol):
            self._end_track(out, SUCCEEDED)
            return None
        if self._check_progress(out, job, now, 0.0, -abs(gc.heading_error(yaw, job.goal_yaw))):
            return None
        return self.lon.limit_accel(0.0, gc.align_command(yaw, job.goal_yaw), dt)

    def _straight_step(self, out, job, now, dt, x, y, yaw):
        c, g = self.p.core, job.goal
        sign = 1.0 if g.distance >= 0 else -1.0
        dx, dy = x - job.x0, y - job.y0
        along = math.cos(job.yaw0) * dx + math.sin(job.yaw0) * dy
        job.lateral_error = -math.sin(job.yaw0) * dx + math.cos(job.yaw0) * dy
        job.remaining = max(0.0, abs(g.distance) - sign * along)
        if job.remaining <= c.straight_tolerance:
            self._end_track(out, SUCCEEDED)
            return None
        if self._check_progress(out, job, now, 0.0, sign * along):
            return None
        v = sign * self.lon.straight_speed(job.remaining, sign < 0)
        w = float(np.clip(c.straight_heading_gain * wrap(job.yaw0 - yaw), -c.straight_w_max, c.straight_w_max))
        v, w = self.lon.wheel_limit(v, w)
        return self.lon.limit_accel(v, w, dt)

    def _spin_step(self, out, job, now, dt, yaw):
        c, g = self.p.core, job.goal
        sign = 1.0 if g.angle >= 0 else -1.0
        job.turned += wrap(yaw - job.last_yaw)
        job.last_yaw = yaw
        job.remaining = max(0.0, abs(g.angle) - sign * job.turned)
        if job.remaining <= c.spin_tolerance:
            self._end_track(out, SUCCEEDED)
            return None
        if self._check_progress(out, job, now, 0.0, sign * job.turned):
            return None
        w = sign * min(self.p.longitudinal.w_spin, max(c.spin_w_min, c.spin_gain * job.remaining))
        return self.lon.limit_accel(0.0, w, dt)

    # ---- arm ----------------------------------------------------------------------------------------------------
    def _arm_status(self, out, robot, state, fault='', detail=''):
        pos = self.gripper.position(robot)
        out.arm_status.append(ArmStatusData(
            id=self.arm.goal.id, state=state, phase=self.arm.phase, holding=bool(self.gripper.holding(robot)),
            gripper_position=math.nan if pos is None else float(pos), fault_code=fault, fault_detail=detail))

    def _cancel_arm(self, out, robot, detail):
        if not self.arm.busy:
            return []
        ids = self.arm.cancel(detail)
        self._report_arm_end(out, robot)
        return ids

    def _report_arm_end(self, out, robot):
        if self.arm.goal is not None and self.arm.result is not None and not self.arm_reported:
            state, fault, detail = self.arm.result
            self._arm_status(out, robot, {'SUCCEEDED': SUCCEEDED, 'FAILED': FAILED, 'CANCELED': CANCELED}[state],
                             fault, detail)
            self.arm_reported = True

    def _on_arm_goal(self, out, g, now, robot):
        if g.mode == ARM_STOP:
            out.traj_cancels += self._cancel_arm(out, robot, f'stopped by goal {g.id}')
            pos = self.gripper.position(robot)
            out.arm_status.append(ArmStatusData(id=g.id, state=SUCCEEDED, phase='stop',
                                                holding=bool(self.gripper.holding(robot)),
                                                gripper_position=math.nan if pos is None else float(pos)))
            return
        out.traj_cancels += self._cancel_arm(out, robot, f'replaced by goal {g.id}')
        self.arm.start(g, now, robot)
        self.arm_reported = False
        self.arm_status_t = -math.inf

    def _arm_step(self, out, now, robot, results):
        reqs, cancels = self.arm.tick(now, robot, results)
        out.traj_requests += reqs
        out.traj_cancels += cancels
        if self.arm.busy:
            if now - self.arm_status_t >= 1.0 / self.p.core.status_rate - 1e-6:
                self.arm_status_t = now
                self._arm_status(out, robot, RUNNING)
        else:
            self._report_arm_end(out, robot)
