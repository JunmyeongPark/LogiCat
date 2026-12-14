"""Arm: named poses, pick and place sequences (no ROS).

Ported from logicat_executor/ik_executor.py (same steps and fault codes) and logicat_mission arm_motion.cpp (named
poses, duration from the joint that moves most). The module never talks to ROS: it hands out trajectory requests
(joint names, points, times) that control_master sends as FollowJointTrajectory goals, and gets their results back.

  POSE   move to drive / observe / carry / bin_look (joint1 overridden when not NaN), one point,
         duration = max(min_duration, largest joint change / speed)
  PICK   open -> approach (pre pose) -> descend (straight line) -> close -> check (F21: back up, fail) -> lift
         -> verify (F21 if lost). Out of reach: F20. pick_method 'vla' sends the whole pick to /execute_pick (learning/smolvla/pick_server.py) and checks the grip
         pick_method 'dwell' (state-machine tests without grasping, 2026-12-10): the arm does not reach; the gripper goes
         to `dwell_hold` (reads "holding" with nothing in the jaws), waits `dwell_time`, succeeds. PLACE then opens and
         closes the gripper in place (reads empty). The F21 / F22 checks stay, so a gripper opened by hand still counts.
  PLACE  F22 if not holding -> reach (above the release point) -> F22 if dropped -> descend -> release (open)
         -> retract. Out of reach (even pulled 8 cm closer): F30
  GRIP   open or close the gripper only
A failed or rejected trajectory, or missing /joint_states, is F90. The time budget `timeout` is off (0) by default.
A sequence is a generator that yields steps: ('traj', controller, names, points, times, velocities) or
('wait', seconds); tick() runs it as far as it can without waiting.
"""
import math
from dataclasses import dataclass, field

import numpy as np

from logicat_control import arm_ik
from logicat_control.gripper_controller import GripperController

# ArmGoal modes (logicat_interfaces/msg/ArmGoal.msg)
POSE, PICK, PLACE, GRIP, STOP = 0, 1, 2, 3, 4

# FaultCode.msg
F20_CANNOT_GRASP = 'F20'
F21_GRASP_MISSED = 'F21'
F22_DROPPED = 'F22'
F30_CANNOT_PLACE = 'F30'
F90_MODULE_ERROR = 'F90'


@dataclass
class ArmParams:
    pick_method: str = 'ik'                                    # 'ik', 'vla' (/execute_pick) or 'dwell' (no reach)
    dwell_hold: float = 0.010      # m, dwell: gripper position that reads "holding" (closed + margin .. open threshold)
    dwell_time: float = 1.0        # s, dwell: "the arm did it"
    drive_pose: list = field(default_factory=lambda: [0.0, -0.446, -1.072, 1.985])
    observe_pose: list = field(default_factory=lambda: [0.0, -0.446, -1.072, 1.985])
    carry_pose: list = field(default_factory=lambda: [0.0, -1.0, 0.7, 0.3])
    bin_look_pose: list = field(default_factory=lambda: [0.0, -1.0, 0.7, 0.3])
    speed: float = 0.6             # rad/s of the joint that moves most (POSE)
    min_duration: float = 1.0      # s (POSE)
    move_time: float = 2.0         # s, joint-space move to the first waypoint (PICK / PLACE)
    segment_time: float = 1.2      # s, one straight Cartesian segment (PICK / PLACE)
    bin_release_z: float = 0.25    # TCP height over a bin opening [m], unverified
    floor_release_z: float = 0.0   # 0: last grasp height + floor_clearance
    floor_clearance: float = 0.010
    default_grasp_z: float = 0.09  # m, when the object height is unknown
    grasp_height_ratio: float = 0.7    # grasp at this fraction of the object height (ArmGoal 0 = this)
    timeout: float = 0.0           # s per ArmGoal, 0 = off
    # vla: trust the pick server's own grip result (it closes under the goal current and reports holding), no second
    # check by gripper position (user 2026-12-13: pa10 reads closed while holding, F21 after a HOLDING pick)
    vla_trust_grip: bool = False
    # Bin release by a fixed arm pose (user 2026-12-13): joint1 turned to the bin, joints 2-4 = place_pose (the arm
    # stretched forward over the bin), open. Empty = the IK place (above, descend, release, back up).
    place_pose: list = field(default_factory=list)
    # After a release the gripper goes to camera_grip (the jaw position the wrist-camera jaw mask was made for), so
    # the search afterwards does not see open jaws as objects at the image border (user 2026-12-13). False = left open.
    close_after_place: bool = False
    camera_grip: float = -0.010
    # POSE names with the suffix "_slow" (observe_slow, bin_look_slow): the same pose at this speed [rad/s], for the
    # mission's joint1 sweep (search.sweep, detecting while turning). 0 = the normal speed.
    slow_speed: float = 0.0
    # POSE trajectories start with a point at the measured joints, at rest, after start_lead s: the arm controller
    # starts a new trajectory from the measured velocity, and pa10's joint velocities read up to 4 rad/s at rest, so a
    # long (slow) move first swung joint1 the other way to its limit (-2.83 rad, user 2026-12-13 09:05). 0 = off.
    start_lead: float = 0.0


@dataclass
class ArmGoalData:
    id: int
    mode: int
    pose_name: str = ''
    joint1: float = math.nan
    target: tuple = None           # (x, y, z) in base_link, None if missing / not transformable
    target_detail: str = ''        # why target is None
    object_class: str = ''
    posture: int = 0
    yaw: float = 0.0
    grasp_height_ratio: float = 0.0
    object_height: float = 0.0
    bin_class: str = ''
    grip_open: bool = False


@dataclass
class TrajRequest:
    id: int
    controller: str                # 'arm' or 'gripper'
    joint_names: list
    points: list                   # positions per point
    times: list                    # time_from_start per point [s]
    velocities: list = None        # for the last point only (POSE: zeros, as arm_motion.cpp), None = not set
    pick: dict = None              # controller 'execute_pick': the ExecutePick goal fields (pick_method vla)


@dataclass
class TrajResult:
    id: int
    ok: bool
    detail: str = ''
    code: str = ''                  # execute_pick: the executor's fault code (F20 / F21 / F90 ...)


class ArmFault(Exception):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code, self.detail = code, detail


class ArmController:
    def __init__(self, params=None, gripper=None):
        self.p = params or ArmParams()
        self.gripper = gripper or GripperController()
        self.next_id = 0
        self.last_grasp_z = None
        self.robot = None
        self._idle()

    def _idle(self):
        self.goal = None
        self.seq = None
        self.waiting = None        # request id we wait for
        self.waiting_pick = False  # that request is an execute_pick: its result goes into the sequence
        self.until = None          # time we wait until
        self.phase = ''
        self.result = None         # (state 'SUCCEEDED' / 'FAILED' / 'CANCELED', fault code, detail) once finished

    @property
    def busy(self):
        return self.goal is not None and self.result is None

    # --- goals ---------------------------------------------------------------------------------------------------
    def start(self, goal, now, robot):
        self._idle()
        self.goal, self.t0, self.robot = goal, now, robot
        body = {POSE: self._pose, PICK: self._pick, PLACE: self._place, GRIP: self._grip}.get(goal.mode)
        self.seq = body(goal) if body else self._unknown(goal)

    def cancel(self, detail='canceled'):
        """End the running goal CANCELED; returns the request ids to cancel."""
        ids = [self.waiting] if self.busy and self.waiting is not None else []
        if self.busy:
            self.result = ('CANCELED', '', detail)
            self.seq.close()
        self.waiting = None
        return ids

    def tick(self, now, robot, results):
        """Advance the running sequence. results: TrajResult list. Returns (requests, cancel ids)."""
        self.robot = robot
        out, cancels = [], []
        if not self.busy:
            return out, cancels
        if self.p.timeout > 0 and now - self.t0 > self.p.timeout:
            cancels = self.cancel()
            self.result = ('FAILED', F90_MODULE_ERROR, 'executor timeout')
            return out, cancels
        send = None                                  # value sent into the generator
        if self.waiting is not None:
            res = next((r for r in results if r.id == self.waiting), None)
            if res is None:
                return out, cancels
            self.waiting = None
            if self.waiting_pick:                    # the sequence reads the executor's result itself
                self.waiting_pick = False
                send = res
            elif not res.ok:
                self.result = ('FAILED', F90_MODULE_ERROR, res.detail or 'trajectory failed')
                self.seq.close()
                return out, cancels
        if self.until is not None:
            if now < self.until:
                return out, cancels
            self.until = None
        while True:
            try:
                step, send = self.seq.send(send), None
            except StopIteration:
                self.result = ('SUCCEEDED', '', '')
                break
            except ArmFault as e:
                self.result = ('FAILED', e.code, e.detail)
                break
            if step[0] == 'execute_pick':           # ('execute_pick', goal fields): the VLA pick server
                self.next_id += 1
                out.append(TrajRequest(self.next_id, 'execute_pick', [], [], [], None, pick=step[1]))
                self.waiting, self.waiting_pick = self.next_id, True
                break
            if step[0] == 'traj':
                _, ctrl, names, points, times, vel = step
                self.next_id += 1
                out.append(TrajRequest(self.next_id, ctrl, list(names), [list(map(float, q)) for q in points],
                                       list(times), vel))
                self.waiting = self.next_id
                break
            if step[1] > 0:                          # ('wait', seconds)
                self.until = now + step[1]
                break
        return out, cancels

    # --- helpers (steps) -----------------------------------------------------------------------------------------
    def _holding(self):
        h = self.gripper.holding(self.robot)
        if h is None:
            raise ArmFault(F90_MODULE_ERROR, 'no /joint_states for the gripper')
        return h

    def _gripper_steps(self, open_):
        names, points, times = self.gripper.command(open_)
        yield ('traj', 'gripper', names, points, times, None)
        yield ('wait', self.gripper.p.settle)

    def _gripper_to(self, pos):
        pos = min(max(pos, arm_ik.GRIP_MIN), arm_ik.GRIP_MAX)
        yield ('traj', 'gripper', [self.gripper.p.joint], [[pos]], [self.gripper.p.gripper_time], None)
        yield ('wait', self.gripper.p.settle)

    def _move_to(self, q):
        yield ('traj', 'arm', arm_ik.ARM_JOINTS, [q], [self.p.move_time], None)

    def _follow(self, qs):
        dt = self.p.segment_time / len(qs)
        yield ('traj', 'arm', arm_ik.ARM_JOINTS, qs, [dt * (k + 1) for k in range(len(qs))], None)

    def pose_duration(self, target, speed=0.0):
        """arm_motion.cpp: the joint that moves most sets the time (unknown joint: pi/2)."""
        largest = 0.0
        for name, q in zip(arm_ik.ARM_JOINTS, target):
            now = self.robot.joint(name) if self.robot is not None else None
            largest = max(largest, abs(q - now) if now is not None else math.pi / 2)
        return max(self.p.min_duration, largest / (speed if speed > 0 else self.p.speed))

    def _release_close(self):
        if self.p.close_after_place:
            self.phase = 'close'
            yield from self._gripper_to(self.p.camera_grip)

    def grasp_z(self, g):
        if g.object_height > 0:
            ratio = g.grasp_height_ratio if g.grasp_height_ratio > 0 else self.p.grasp_height_ratio
            return g.object_height * ratio
        return self.p.default_grasp_z

    # --- sequences -----------------------------------------------------------------------------------------------
    def _unknown(self, g):
        raise ArmFault(F90_MODULE_ERROR, f'unknown ArmGoal mode {g.mode}')
        yield  # noqa: unreachable - makes this a generator

    def _pose(self, g):
        poses = {'drive': self.p.drive_pose, 'observe': self.p.observe_pose, 'carry': self.p.carry_pose,
                 'bin_look': self.p.bin_look_pose}
        name, speed = g.pose_name, 0.0
        if name.endswith('_slow'):
            name, speed = name[:-len('_slow')], self.p.slow_speed
        if name not in poses:
            raise ArmFault(F90_MODULE_ERROR, f'unknown pose "{g.pose_name}"')
        q = np.array(poses[name], dtype=float)
        if not math.isnan(g.joint1):
            q[0] = g.joint1
        if np.any(q < arm_ik.LIMITS[:, 0]) or np.any(q > arm_ik.LIMITS[:, 1]):
            raise ArmFault(F90_MODULE_ERROR, f'pose {g.pose_name} {np.round(q, 3).tolist()} outside the joint limits')
        self.phase = 'move'
        T = self.pose_duration(q, speed)
        now = [self.robot.joint(n) if self.robot is not None else None for n in arm_ik.ARM_JOINTS]
        if self.p.start_lead > 0 and all(v is not None for v in now):
            yield ('traj', 'arm', arm_ik.ARM_JOINTS, [np.array(now, dtype=float), q],
                   [self.p.start_lead, self.p.start_lead + T], [[0.0] * 4, [0.0] * 4])
            return
        yield ('traj', 'arm', arm_ik.ARM_JOINTS, [q], [T], [0.0] * 4)

    def _grip(self, g):
        self.phase = 'open' if g.grip_open else 'close'
        yield from self._gripper_steps(g.grip_open)

    def _pick(self, g):
        if self.p.pick_method == 'dwell':
            self.phase = 'close'
            yield from self._gripper_to(self.p.dwell_hold)
            yield ('wait', self.p.dwell_time)
            self.phase = 'verify'
            if not self._holding():
                raise ArmFault(F21_GRASP_MISSED, f'dwell: gripper reads empty ({self.gripper.position(self.robot):.4f} m)')
            self.last_grasp_z = self.grasp_z(g)
            return
        if self.p.pick_method == 'vla':
            # the VLA pick server (learning/smolvla/pick_server.py, /execute_pick) does open, reach, close and lift
            if g.target is None:
                raise ArmFault(F20_CANNOT_GRASP, g.target_detail or 'no target')
            self.phase = 'vla'
            res = yield ('execute_pick', dict(target=tuple(g.target), object_class=g.object_class, posture=g.posture,
                                              yaw=g.yaw, grasp_z=self.grasp_z(g)))
            if not res.ok:
                raise ArmFault(res.code or F90_MODULE_ERROR, res.detail or 'execute_pick failed')
            self.phase = 'verify'
            if not self.p.vla_trust_grip and not self._holding():
                raise ArmFault(F21_GRASP_MISSED, f'vla: gripper reads empty ({self.gripper.position(self.robot):.4f} m)')
            self.last_grasp_z = self.grasp_z(g)
            return
        if self.p.pick_method != 'ik':
            raise ArmFault(F90_MODULE_ERROR, f'unknown pick_method "{self.p.pick_method}"')
        if g.target is None:
            raise ArmFault(F20_CANNOT_GRASP, g.target_detail or 'no target')
        x, y = g.target[0], g.target[1]
        z = self.grasp_z(g)
        plan = arm_ik.plan_pick(x, y, z)
        if plan is None:
            raise ArmFault(F20_CANNOT_GRASP, f'out of reach: x {x:.3f} y {y:.3f} grasp z {z:.3f}')
        self.phase = 'open'
        yield from self._gripper_steps(True)
        self.phase = 'approach'
        yield from self._move_to(plan['pre'])
        self.phase = 'descend'
        yield from self._follow(plan['down'])
        self.phase = 'close'
        yield from self._gripper_steps(False)
        self.phase = 'check'
        if not self._holding():
            pos = self.gripper.position(self.robot)
            yield from self._follow(plan['up'])
            raise ArmFault(F21_GRASP_MISSED, f'gripper closed on nothing ({pos:.4f} m)')
        self.phase = 'lift'
        yield from self._follow(plan['up'])
        self.phase = 'verify'
        yield ('wait', self.gripper.p.settle)
        if not self._holding():
            raise ArmFault(F21_GRASP_MISSED, f'lost while lifting ({self.gripper.position(self.robot):.4f} m)')
        self.last_grasp_z = z

    def _place(self, g):
        if not self._holding():
            raise ArmFault(F22_DROPPED, 'gripper empty before the place')
        if g.target is None:
            raise ArmFault(F30_CANNOT_PLACE, g.target_detail or 'no target')
        if self.p.pick_method == 'dwell':   # no reach: release in place
            yield ('wait', self.p.dwell_time)
            if not self._holding():
                raise ArmFault(F22_DROPPED, 'dropped before the release point')
            self.phase = 'release'
            yield from self._gripper_steps(True)
            yield from self._gripper_steps(False)   # closed again: reads empty, ready for the next pick check
            return
        x, y = g.target[0], g.target[1]
        if g.bin_class != 'floor' and len(self.p.place_pose) == 3:
            j1 = float(np.clip(math.atan2(y, x - arm_ik.J1_X), *arm_ik.LIMITS[0]))
            self.phase = 'reach'
            yield from self._move_to(np.array([j1] + [float(v) for v in self.p.place_pose]))
            self.phase = 'release'
            yield from self._gripper_steps(True)
            yield from self._release_close()
            return
        if g.bin_class == 'floor':
            z = self.p.floor_release_z if self.p.floor_release_z > 0 else \
                (self.last_grasp_z or self.p.default_grasp_z) + self.p.floor_clearance
        else:
            z = self.p.bin_release_z
        plan = arm_ik.plan_place(x, y, z)
        if plan is None:
            raise ArmFault(F30_CANNOT_PLACE, f'out of reach: x {x:.3f} y {y:.3f} z {z:.3f}')
        self.phase = 'reach'
        yield from self._move_to(plan['above'])
        if not self._holding():
            raise ArmFault(F22_DROPPED, 'dropped before the release point')
        self.phase = 'descend'
        yield from self._follow(plan['down'])
        self.phase = 'release'
        yield from self._gripper_steps(True)
        self.phase = 'retract'
        yield from self._follow(plan['up'])
        yield from self._release_close()
        # No camera check here: F31 (fell outside the bin) is not detected (as ik_executor).
