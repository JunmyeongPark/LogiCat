#!/usr/bin/env python3
"""Manual /execute_pick and /execute_place servers for state machine tests without the lower planners.

Stands in for logicat_executor (IK / VLA): every pick or place goal is printed and waits for a key in this
terminal. The arm does not move; only the gripper is commanded so the mission's grip check
(grip.closed + empty_margin < gripper_left_joint < grip.open_threshold = holding) sees what the operator chose.

    Enter  success   pick: gripper to --hold (0.010, reads "holding" with or without an object in the jaws)
                     place: gripper opens (--open), then closes (--closed): reads empty
    f      failure   pick: F21 grasp missed (gripper closed), place: F31 place missed
    c      cannot    pick: F20 cannot grasp, place: F30 cannot place
    x      module error F90

Run in its own terminal (needs the keyboard), with the mission started with start_executor:=false and the
longer pick/place timeouts of tools/dev/manual_mission.yaml (mission.yaml gives 45 s / 40 s):

    python3 src/tools/dev/manual_executor.py [--hold 0.010] [--no-gripper]
    ros2 launch logicat_mission real.launch.py start_executor:=false \
        maze:="<maze.yaml> $PWD/src/tools/dev/manual_mission.yaml"
"""
import argparse
import math
import select
import sys
import threading
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from logicat_interfaces.action import ExecutePick, ExecutePlace
from logicat_interfaces.msg import FaultCode
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

GRIPPER_JOINT = 'gripper_left_joint'
FAULTS = {
    'pick': {'f': (FaultCode.F21_GRASP_MISSED, 'manual: grasp missed'),
             'c': (FaultCode.F20_CANNOT_GRASP, 'manual: cannot grasp'),
             'x': (FaultCode.F90_MODULE_ERROR, 'manual: module error')},
    'place': {'f': (FaultCode.F31_PLACE_MISSED, 'manual: place missed'),
              'c': (FaultCode.F30_CANNOT_PLACE, 'manual: cannot place'),
              'x': (FaultCode.F90_MODULE_ERROR, 'manual: module error')},
}


class Canceled(Exception):
    pass


class ManualExecutor(Node):
    def __init__(self, args):
        super().__init__('manual_executor')
        self.a = args
        self.lock = threading.Lock()
        self.grip = math.nan
        cb = ReentrantCallbackGroup()
        self.create_subscription(JointState, '/joint_states', self.on_js, 20, callback_group=cb)
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                                    callback_group=cb)
        common = dict(goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=cb)
        ActionServer(self, ExecutePick, '/execute_pick', execute_callback=self.pick, **common)
        ActionServer(self, ExecutePlace, '/execute_place', execute_callback=self.place, **common)
        self.get_logger().info('manual_executor ready: /execute_pick, /execute_place wait for a key here')

    def on_js(self, msg):
        if GRIPPER_JOINT in msg.name:
            i = msg.name.index(GRIPPER_JOINT)
            if i < len(msg.position):
                self.grip = msg.position[i]

    def on_goal(self, _):
        return GoalResponse.REJECT if self.lock.locked() else GoalResponse.ACCEPT

    def ask(self, gh, what):
        """Wait for a key line on stdin; returns '' (Enter) or 'f' / 'c' / 'x'. Raises Canceled."""
        print(f'\n=== {what}\n    [Enter] 성공   f 실패   c 불가   x 모듈 오류  > ', end='', flush=True)
        t0 = time.monotonic()
        while True:
            if gh.is_cancel_requested:
                print('\n    (미션이 목표를 취소함)', flush=True)
                raise Canceled()
            r, _, _ = select.select([sys.stdin], [], [], 0.1)
            if r:
                line = sys.stdin.readline().strip().lower()
                if line in ('', 'f', 'c', 'x'):
                    print(f'    -> {line or "성공"} ({time.monotonic() - t0:.0f} s)', flush=True)
                    return line
                print('    Enter / f / c / x  > ', end='', flush=True)

    def move_gripper(self, pos, gh):
        if self.a.no_gripper:
            return
        if not self.gripper.wait_for_server(timeout_sec=2.0):
            self.get_logger().warn('gripper_controller not available')
            return
        traj = JointTrajectory(joint_names=[GRIPPER_JOINT])
        sec = self.a.grip_time
        traj.points.append(JointTrajectoryPoint(positions=[float(pos)],
                                                time_from_start=Duration(sec=int(sec), nanosec=int(sec % 1 * 1e9))))
        fut = self.gripper.send_goal_async(FollowJointTrajectory.Goal(trajectory=traj))
        deadline = time.monotonic() + sec + 3.0
        while not fut.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if fut.done() and fut.result().accepted:
            res = fut.result().get_result_async()
            while not res.done() and time.monotonic() < deadline and not gh.is_cancel_requested:
                time.sleep(0.02)
        time.sleep(0.3)  # let /joint_states settle

    def run(self, gh, kind, text, result):
        with self.lock:
            try:
                key = self.ask(gh, text)
                if key == '':
                    if kind == 'pick':
                        self.move_gripper(self.a.hold, gh)
                    else:
                        self.move_gripper(self.a.open, gh)
                        self.move_gripper(self.a.closed, gh)
                    result.success = True
                else:
                    code, detail = FAULTS[kind][key]
                    if kind == 'pick':
                        self.move_gripper(self.a.closed, gh)
                    result.success = False
                    result.fault = FaultCode(code=code, detail=detail)
                if kind == 'pick':
                    result.gripper_position = float(self.grip)
                gh.succeed()
            except Canceled:
                gh.canceled()
            print(f'    gripper_left_joint {self.grip:+.4f}', flush=True)
            return result

    def pick(self, gh):
        r = gh.request
        p = r.object_pose.pose.position
        text = (f'PICK {r.object_class} posture {r.posture}  at base_link x {p.x:.2f} y {p.y:.2f}  '
                f'grasp_h {r.grasp_height:.3f}  "{r.task_text}"')
        return self.run(gh, 'pick', text, ExecutePick.Result())

    def place(self, gh):
        r = gh.request
        p = r.place_pose.pose.position
        text = f'PLACE {r.object_class} -> {r.bin_class}  at base_link x {p.x:.2f} y {p.y:.2f} z {p.z:.2f}  "{r.task_text}"'
        return self.run(gh, 'place', text, ExecutePlace.Result())


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--hold', type=float, default=0.010, help='gripper position after a manual pick [m]')
    ap.add_argument('--open', type=float, default=0.0215, help='gripper open command [m]')
    ap.add_argument('--closed', type=float, default=-0.003, help='gripper closed command [m]')
    ap.add_argument('--grip-time', type=float, default=1.0, help='gripper move time [s]')
    ap.add_argument('--no-gripper', action='store_true', help='do not move the gripper (keys only)')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = ManualExecutor(args)
    ex = MultiThreadedExecutor()
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    except Exception:          # Ctrl+C shuts the context down while spin() waits
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
