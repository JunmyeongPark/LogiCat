"""S3-A: arm_controller / gripper_controller through ControlCore with a fake trajectory executor (mock arm)."""
import math

import pytest

from logicat_control import arm_ik
from logicat_control import core as C
from logicat_control.arm_controller import GRIP, PICK, PLACE, POSE, STOP, ArmGoalData, TrajResult
from logicat_control.core import ControlCore, Inputs, Params
from logicat_control.robot_state import RobotState

DT = 0.02
DRIVE = [0.0, -0.446, -1.072, 1.985]
CARRY = [0.0, -1.0, 0.7, 0.3]


class FakeArm:
    """Executes each trajectory in its last time_from_start, then reports the result. The gripper stops on the
    object (0.016 m) when one is between the jaws, else closes fully."""

    def __init__(self, joints=DRIVE, gripper=0.0215, obj=True, fail=()):
        self.joints = dict(zip(arm_ik.ARM_JOINTS, joints))
        self.joints[arm_ik.GRIPPER_JOINT] = gripper
        self.obj = obj
        self.fail = set(fail)        # request numbers (1-based, in send order) that fail
        self.running = []            # (done time, request)
        self.requests = []
        self.canceled = []

    pick_result = (True, '', '')   # execute_pick: (success, fault code, detail)

    def send(self, now, req):
        self.requests.append(req)
        self.running.append((now + (req.times[-1] if req.times else 1.0), req))

    def cancel(self, rid):
        self.canceled.append(rid)
        self.running = [(t, r) for t, r in self.running if r.id != rid]

    def step(self, now):
        results, keep = [], []
        for t, r in self.running:
            if now < t:
                keep.append((t, r))
                continue
            n = self.requests.index(r) + 1
            if n in self.fail:
                results.append(TrajResult(r.id, False, 'error -4 PATH_TOLERANCE_VIOLATED'))
                continue
            if r.controller == 'execute_pick':      # the VLA pick server: grips (or not) and reports
                ok, code, detail = self.pick_result
                if ok and self.obj:
                    self.joints[arm_ik.GRIPPER_JOINT] = 0.016
                results.append(TrajResult(r.id, ok, detail, code))
                continue
            for name, q in zip(r.joint_names, r.points[-1]):
                if name == arm_ik.GRIPPER_JOINT and q < 0.016 and self.obj:
                    q = 0.016
                self.joints[name] = q
            results.append(TrajResult(r.id, True))
        self.running = keep
        return results


class ArmRun:
    def __init__(self, fake=None, params=None):
        self.core = ControlCore(params or Params())
        self.fake = fake or FakeArm()
        self.k = 0
        self.status = []
        self.results = []

    def tick(self, goals=(), estop=False):
        now = self.k * DT
        out = self.core.tick(now, RobotState(joints=dict(self.fake.joints)),
                             Inputs(arm_goals=list(goals), estop=estop, traj_results=self.results))
        for rid in out.traj_cancels:
            self.fake.cancel(rid)
        for req in out.traj_requests:
            self.fake.send(now, req)
        self.status += out.arm_status
        assert out.cmd in (None, (0.0, 0.0))     # the arm never moves the base (/estop: zero command)
        self.k += 1
        self.results = self.fake.step(self.k * DT)
        return out

    def until_end(self, gid, t_max=60.0):
        while self.k * DT < t_max:
            self.tick()
            end = [s for s in self.status if s.id == gid and s.state != C.RUNNING]
            if end:
                return end[0]
        raise AssertionError(f'arm goal {gid} did not end')

    def phases(self, gid):
        out = []
        for s in self.status:
            if s.id == gid and s.phase and (not out or out[-1] != s.phase):
                out.append(s.phase)
        return out


def pick_goal(gid=1, x=0.19, y=0.0, height=0.134):
    return ArmGoalData(gid, PICK, target=(x, y, 0.0), object_class='can', object_height=height)


def test_pose_duration_follows_largest_joint_change():
    run = ArmRun()
    run.tick([ArmGoalData(1, POSE, pose_name='carry')])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED
    req = run.fake.requests[0]
    assert req.controller == 'arm' and req.joint_names == arm_ik.ARM_JOINTS
    assert req.points == [CARRY] and req.velocities == [0.0] * 4
    largest = max(abs(a - b) for a, b in zip(CARRY, DRIVE))      # joint3: 1.772 rad
    assert req.times == [pytest.approx(max(1.0, largest / 0.6))]
    assert run.fake.joints['joint3'] == 0.7


def test_pose_joint1_override_and_min_duration():
    run = ArmRun()
    run.tick([ArmGoalData(1, POSE, pose_name='observe', joint1=0.3)])
    assert run.until_end(1).state == C.SUCCEEDED
    req = run.fake.requests[0]
    assert req.points[0][0] == 0.3 and req.points[0][1:] == DRIVE[1:]
    assert req.times == [pytest.approx(1.0)]                     # 0.3 rad / 0.6 rad/s < min_duration


def test_pose_unknown_joints_and_bad_name():
    run = ArmRun(FakeArm())
    run.fake.joints = {}                                          # no /joint_states: pi/2 per joint
    run.tick([ArmGoalData(1, POSE, pose_name='drive')])
    run.until_end(1)
    assert run.fake.requests[0].times == [pytest.approx(math.pi / 2 / 0.6)]
    run.tick([ArmGoalData(2, POSE, pose_name='dance')])
    end = run.until_end(2)
    assert end.state == C.FAILED and end.fault_code == 'F90'


def test_pick_success():
    run = ArmRun(FakeArm(obj=True))
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.holding
    assert [r.controller for r in run.fake.requests] == ['gripper', 'arm', 'arm', 'gripper', 'arm']
    assert run.fake.requests[0].points == [[0.0215]] and run.fake.requests[3].points == [[-0.003]]
    assert run.phases(1) == ['open', 'approach', 'descend', 'close', 'lift', 'verify']   # 'check' takes no time
    plan = arm_ik.plan_pick(0.19, 0.0, 0.134 * 0.7)
    assert run.fake.requests[1].points[0] == pytest.approx(list(plan['pre']))
    assert run.fake.requests[1].times == [2.0]                    # move_time
    assert len(run.fake.requests[2].points) == 8                  # straight line, segment_time 1.2 s
    assert run.fake.requests[2].times[-1] == pytest.approx(1.2)
    assert run.core.arm.last_grasp_z == pytest.approx(0.134 * 0.7)


def test_pick_grasp_missed_f21():
    run = ArmRun(FakeArm(obj=False))
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F21' and not end.holding
    # backs up along the lift line before failing (as ik_executor)
    assert [r.controller for r in run.fake.requests] == ['gripper', 'arm', 'arm', 'gripper', 'arm']
    assert run.phases(1)[-1] == 'check' and 'lift' not in run.phases(1)


def test_pick_unreachable_f20():
    run = ArmRun()
    run.tick([pick_goal(x=0.45)])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F20'
    assert run.fake.requests == []
    run.tick([ArmGoalData(2, PICK, target=None, target_detail='no TF')])
    end = run.until_end(2)
    assert end.fault_code == 'F20' and end.fault_detail == 'no TF'


def test_place_not_holding_f22():
    run = ArmRun(FakeArm(gripper=-0.003))
    run.tick([ArmGoalData(1, PLACE, target=(0.25, 0.0, 0.0), bin_class='bin_can')])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F22'
    assert run.fake.requests == []


def test_place_unreachable_f30():
    run = ArmRun(FakeArm(gripper=0.016))
    run.tick([ArmGoalData(1, PLACE, target=(0.60, 0.0, 0.0), bin_class='bin_can')])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F30'


def test_place_bin_and_floor_after_pick():
    run = ArmRun(FakeArm(obj=True))
    run.tick([pick_goal()])
    assert run.until_end(1).state == C.SUCCEEDED
    n = len(run.fake.requests)
    run.tick([ArmGoalData(2, PLACE, target=(0.25, 0.0, 0.0), bin_class='bin_can')])
    end = run.until_end(2)
    assert end.state == C.SUCCEEDED
    assert [r.controller for r in run.fake.requests[n:]] == ['arm', 'arm', 'gripper', 'arm']
    assert run.phases(2) == ['reach', 'descend', 'release', 'retract']
    plan = arm_ik.plan_place(0.25, 0.0, 0.25)                      # bin_release_z
    assert run.fake.requests[n].points[0] == pytest.approx(list(plan['above']))
    # floor: last grasp height + 1 cm
    run.fake.obj = True
    run.tick([pick_goal(3)])
    run.until_end(3)
    n = len(run.fake.requests)
    run.tick([ArmGoalData(4, PLACE, target=(0.20, 0.0, 0.0), bin_class='floor')])
    assert run.until_end(4).state == C.SUCCEEDED
    plan = arm_ik.plan_place(0.20, 0.0, 0.134 * 0.7 + 0.010)
    assert run.fake.requests[n].points[0] == pytest.approx(list(plan['above']))


@pytest.mark.parametrize('open_,pos', [(True, 0.0215), (False, -0.003)])
def test_grip_open_close(open_, pos):
    run = ArmRun(FakeArm(gripper=0.01, obj=False))
    run.tick([ArmGoalData(1, GRIP, grip_open=open_)])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED
    req = run.fake.requests[0]
    assert req.controller == 'gripper' and req.joint_names == [arm_ik.GRIPPER_JOINT]
    assert req.points == [[pos]] and req.times == [1.0]
    assert end.gripper_position == pytest.approx(pos) and end.holding == (pos > -0.001)


def test_stop_cancels_running_goal():
    run = ArmRun()
    run.tick([pick_goal()])
    for _ in range(80):                  # in the approach move
        run.tick()
    rid = run.fake.running[0][1].id
    out = run.tick([ArmGoalData(2, STOP)])
    assert rid in out.traj_cancels and rid in run.fake.canceled
    states = [(s.id, s.state) for s in out.arm_status]
    assert (1, C.CANCELED) in states and (2, C.SUCCEEDED) in states
    n = len(run.fake.requests)
    for _ in range(100):
        run.tick()
    assert len(run.fake.requests) == n   # nothing more sent
    assert [s.state for s in run.status if s.id == 1 and s.state != C.RUNNING] == [C.CANCELED]


def test_estop_and_new_goal_cancel_arm():
    run = ArmRun()
    run.tick([pick_goal()])
    for _ in range(10):
        run.tick()
    out = run.tick([ArmGoalData(2, POSE, pose_name='drive')])
    assert [(s.id, s.state) for s in out.arm_status][0] == (1, C.CANCELED)
    out = run.tick(estop=True)
    assert (2, C.CANCELED) in [(s.id, s.state) for s in out.arm_status]


def test_trajectory_failure_f90():
    run = ArmRun(FakeArm(fail={2}))
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F90' and 'PATH_TOLERANCE' in end.fault_detail


def test_vla_pick_goes_to_execute_pick():
    """pick_method vla: the whole pick is one execute_pick request (object in the arm frame, class, posture, grasp
    height); success and the gripper reading holding -> SUCCEEDED."""
    p = Params()
    p.arm.pick_method = 'vla'
    run = ArmRun(params=p)
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED and end.holding
    assert [r.controller for r in run.fake.requests] == ['execute_pick']
    k = run.fake.requests[0].pick
    assert k['target'] == (0.19, 0.0, 0.0) and k['object_class'] == 'can' and k['grasp_z'] > 0


def test_vla_pick_fault_code_passes_through():
    p = Params()
    p.arm.pick_method = 'vla'
    fake = FakeArm()
    fake.pick_result = (False, 'F21', 'gripper closed on nothing (-0.0030 m) after settled')
    run = ArmRun(fake=fake, params=p)
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F21' and 'closed on nothing' in end.fault_detail


def test_vla_pick_success_but_gripper_empty_is_f21():
    p = Params()
    p.arm.pick_method = 'vla'
    run = ArmRun(fake=FakeArm(obj=False, gripper=-0.003), params=p)
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.FAILED and end.fault_code == 'F21'


def test_dwell_pick_and_place_without_reaching():
    """pick_method dwell (state-machine tests, 2026-12-10): only the gripper moves; pick reads holding with nothing in
    the jaws, place opens and closes it again (reads empty)."""
    p = Params()
    p.arm.pick_method = 'dwell'
    run = ArmRun(FakeArm(gripper=-0.003, obj=False), params=p)
    run.tick([pick_goal()])
    end = run.until_end(1)
    assert end.state == C.SUCCEEDED, end.fault_detail
    assert all(r.joint_names == [arm_ik.GRIPPER_JOINT] for r in run.fake.requests)
    assert run.fake.joints[arm_ik.GRIPPER_JOINT] == p.arm.dwell_hold
    run.tick([ArmGoalData(2, PLACE, target=(0.25, 0.0, 0.0), bin_class='bin_can')])
    end = run.until_end(2)
    assert end.state == C.SUCCEEDED, end.fault_detail
    assert all(r.joint_names == [arm_ik.GRIPPER_JOINT] for r in run.fake.requests)
    assert run.fake.joints[arm_ik.GRIPPER_JOINT] == -0.003


def test_dwell_place_f22_when_the_gripper_was_opened():
    p = Params()
    p.arm.pick_method = 'dwell'
    run = ArmRun(FakeArm(gripper=-0.003, obj=False), params=p)
    run.tick([ArmGoalData(2, PLACE, target=(0.25, 0.0, 0.0), bin_class='bin_can')])
    end = run.until_end(2)
    assert end.state == C.FAILED and end.fault_code == 'F22'


def test_arm_running_status_10hz():
    run = ArmRun()
    run.tick([pick_goal()])
    for _ in range(99):
        run.tick()
    running = [s for s in run.status if s.id == 1 and s.state == C.RUNNING]
    assert 19 <= len(running) <= 21
