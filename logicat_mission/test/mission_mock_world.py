#!/usr/bin/env python3
"""Whole-mission check of logicat_mission against `robot.launch.py mode:=mock` (docs/state-machine-design.md 10).

Plays everything around mission_node that does not exist in mock: the robot's map pose (map -> odom TF),
Nav2 (compute_path_to_pose, is_path_valid, follow_path, backup, spin), the PC perception (detect) and the
pick/place executors (execute_pick, execute_place). The arm and the gripper are the real mock controllers.
The world has three floor objects (one only visible from the viewpoint) and three bins from the config.
Then it starts the hardware state machine (/hw/start) and follows /mission/events until DONE.

    python3 mission_mock_world.py [--scenario normal|miss|stuck] [--timeout 300]

  normal  three objects picked and placed                          -> DONE 3/3
  miss    the first grasp of each object misses (F21, row C8)       -> DONE 3/3
  stuck   the first approach gets stuck (K6, unstick, replan)       -> DONE 3/3
Exits 0 when the mission ends in DONE with 3 placed, 1 otherwise. Nothing moves: mock hardware only.
"""
import argparse
import math
import sys
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from logicat_interfaces.action import Detect, ExecutePick, ExecutePlace
from logicat_interfaces.msg import Detection, FaultCode, HwState, MissionEvent, MissionState
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath, Spin
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Path
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint

STATES = {0: 'WAIT', 1: 'SEARCH', 2: 'PATH_PLANNING', 3: 'PATH_TRACKING', 4: 'PICK', 5: 'PLACE', 6: 'FAULT',
          7: 'DONE'}
BIN_OF = {'can': 'can', 'bottle': 'plastic', 'carton': 'paper'}
SPEED = 0.4        # m/s, faster than the robot to keep the test short
TURN = 1.5         # rad/s
HFOV = math.radians(35)
RANGE = 1.6

# Gripper as on the robot (command range -0.003 .. 0.0225); open = grip_open from real.launch.py (12-07).
GRIP_OPEN, GRIP_CLOSED = 0.0215, -0.003


def yaw_q(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


def q_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def rotate_inv(q, v):
    """Rotate v by the inverse of quaternion q (map vector -> camera frame)."""
    w, x, y, z = q.w, -q.x, -q.y, -q.z
    tx = 2 * (y * v[2] - z * v[1])
    ty = 2 * (z * v[0] - x * v[2])
    tz = 2 * (x * v[1] - y * v[0])
    return (v[0] + w * tx + (y * tz - z * ty), v[1] + w * ty + (z * tx - x * tz), v[2] + w * tz + (x * ty - y * tx))


class World(Node):
    def __init__(self, scenario):
        super().__init__('mission_mock_world')
        self.scenario = scenario
        self.lock = threading.Lock()
        self.pose = [0.0, 0.0, 0.0]            # robot in map
        self.objects = {                       # name: class, x, y, height, state
            'o1': ['can', 0.80, 0.25, 0.12, 'floor'],
            'o2': ['bottle', 0.70, -0.55, 0.20, 'floor'],
            'o3': ['carton', -0.30, 1.30, 0.10, 'floor'],   # behind: only from the viewpoint
        }
        self.bins = {'can': (1.6, 0.0), 'plastic': (1.6, 0.6), 'paper': (1.6, -0.6)}
        self.held = None
        self.misses = set()                    # objects already missed once (scenario miss)
        self.stuck_done = False
        self.follow_goal = 0                   # newest follow_path goal (preemption)
        self.events = []
        self.mission = None
        self.hw = None
        cb = ReentrantCallbackGroup()

        self.tf_pub = self.create_publisher(TFMessage, '/tf', 10)
        self.create_timer(0.02, self.publish_tf)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.cmd_nav = self.create_publisher(TwistStamped, '/cmd_vel_nav', 10)
        self.cmd_out = self.create_publisher(TwistStamped, '/cmd_vel', 10)

        ActionServer(self, ComputePathToPose, '/compute_path_to_pose', self.compute_path, callback_group=cb)
        self.create_service(IsPathValid, '/is_path_valid', self.is_path_valid, callback_group=cb)
        ActionServer(self, FollowPath, '/follow_path', self.follow_path, callback_group=cb,
                     goal_callback=self.accept_follow, cancel_callback=lambda g: CancelResponse.ACCEPT)
        ActionServer(self, BackUp, '/backup', self.backup, callback_group=cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        ActionServer(self, Spin, '/spin', self.spin, callback_group=cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        ActionServer(self, Detect, '/detect', self.detect, callback_group=cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        ActionServer(self, ExecutePick, '/execute_pick', self.execute_pick, callback_group=cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        ActionServer(self, ExecutePlace, '/execute_place', self.execute_place, callback_group=cb,
                     cancel_callback=lambda g: CancelResponse.ACCEPT)
        self.gripper = ActionClient(self, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory',
                                    callback_group=cb)

        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(MissionEvent, '/mission/events', self.on_event, 50, callback_group=cb)
        self.create_subscription(MissionState, '/mission/state', lambda m: setattr(self, 'mission', m), latched,
                                 callback_group=cb)
        self.create_subscription(HwState, '/hw/state', lambda m: setattr(self, 'hw', m), latched, callback_group=cb)
        self.hw_start = self.create_client(Trigger, '/hw/start', callback_group=cb)

    # ---- robot pose ---------------------------------------------------------------------------------------
    def publish_tf(self):
        with self.lock:
            x, y, yaw = self.pose
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x, t.transform.translation.y = x, y
        (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
         t.transform.rotation.w) = yaw_q(yaw)
        self.tf_pub.publish(TFMessage(transforms=[t]))

    def drive_to(self, x, y, yaw, should_stop):
        """Move the pose there at SPEED / TURN; False if should_stop() became true on the way."""
        while True:
            if should_stop():
                return False
            with self.lock:
                px, py, pyaw = self.pose
                dx, dy = x - px, y - py
                dist = math.hypot(dx, dy)
                dyaw = math.atan2(math.sin(yaw - pyaw), math.cos(yaw - pyaw))
                if dist < 1e-3 and abs(dyaw) < 1e-3:
                    self.pose = [x, y, yaw]
                    return True
                step = SPEED * 0.05
                if dist > step:
                    self.pose[0] += dx / dist * step
                    self.pose[1] += dy / dist * step
                else:
                    self.pose[0], self.pose[1] = x, y
                turn = TURN * 0.05
                self.pose[2] = pyaw + max(-turn, min(turn, dyaw))
            time.sleep(0.05)

    # ---- Nav2 -----------------------------------------------------------------------------------------------
    def compute_path(self, gh):
        g = gh.request.goal.pose
        with self.lock:
            sx, sy, _ = self.pose
        gx, gy, gyaw = g.position.x, g.position.y, q_yaw(g.orientation)
        n = max(2, int(math.hypot(gx - sx, gy - sy) / 0.05) + 1)
        heading = math.atan2(gy - sy, gx - sx)
        path = Path()
        path.header.frame_id = 'map'
        for i in range(n):
            p = PoseStamped()
            p.header.frame_id = 'map'
            p.pose.position.x = sx + (gx - sx) * i / (n - 1)
            p.pose.position.y = sy + (gy - sy) * i / (n - 1)
            (p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z,
             p.pose.orientation.w) = yaw_q(gyaw if i == n - 1 else heading)
            path.poses.append(p)
        gh.succeed()
        return ComputePathToPose.Result(path=path)

    def is_path_valid(self, req, res):
        res.success = True
        res.is_valid = True
        return res

    def accept_follow(self, goal):
        self.follow_goal += 1
        return GoalResponse.ACCEPT

    def follow_path(self, gh):
        me = self.follow_goal
        poses = gh.request.path.poses
        self.get_logger().info(f'follow_path {gh.request.controller_id}/{gh.request.goal_checker_id}')
        superseded = lambda: self.follow_goal != me or gh.is_cancel_requested  # noqa: E731
        if self.scenario == 'stuck' and not self.stuck_done and gh.request.controller_id == 'FollowPath':
            self.stuck_done = True   # controller asks to move, collision monitor holds zero, until cancelled
            while not superseded():
                self.cmd_nav.publish(self.twist(0.08))
                self.cmd_out.publish(self.twist(0.0))
                time.sleep(0.05)
            return self.finish(gh, FollowPath.Result())
        for i, p in enumerate(poses):
            remaining = sum(math.hypot(poses[k + 1].pose.position.x - poses[k].pose.position.x,
                                       poses[k + 1].pose.position.y - poses[k].pose.position.y)
                            for k in range(i, len(poses) - 1))
            fb = FollowPath.Feedback()
            fb.tracking_feedback.remaining_path_length = float(remaining)
            fb.tracking_feedback.distance_to_goal = float(remaining)
            gh.publish_feedback(fb)
            yaw = q_yaw(p.pose.orientation)
            if not self.drive_to(p.pose.position.x, p.pose.position.y, yaw, superseded):
                return self.finish(gh, FollowPath.Result())
        gh.succeed()
        return FollowPath.Result()

    def finish(self, gh, result):
        if gh.is_cancel_requested:
            gh.canceled()
        else:
            gh.abort()        # preempted by a newer goal, as Nav2's simple action server does
        return result

    def twist(self, v):
        t = TwistStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.twist.linear.x = v
        return t

    def backup(self, gh):
        d = abs(gh.request.target.x)
        with self.lock:
            x, y, yaw = self.pose
        ok = self.drive_to(x - d * math.cos(yaw), y - d * math.sin(yaw), yaw, lambda: gh.is_cancel_requested)
        return self.finish(gh, BackUp.Result()) if not ok else (gh.succeed() or BackUp.Result())

    def spin(self, gh):
        with self.lock:
            x, y, yaw = self.pose
        ok = self.drive_to(x, y, yaw + gh.request.target_yaw, lambda: gh.is_cancel_requested)
        return self.finish(gh, Spin.Result()) if not ok else (gh.succeed() or Spin.Result())

    # ---- perception ---------------------------------------------------------------------------------------
    def detect(self, gh):
        res = Detect.Result()
        try:
            tf = self.tf.lookup_transform('map', 'camera_color_optical_frame', rclpy.time.Time())
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'detect: no camera TF ({e})')
            res.floor_valid = False
            gh.succeed()
            return res
        q, t = tf.transform.rotation, tf.transform.translation
        res.header.frame_id = 'camera_color_optical_frame'
        res.header.stamp = tf.header.stamp
        n = rotate_inv(q, (0.0, 0.0, 1.0))
        res.floor_plane = [float(n[0]), float(n[1]), float(n[2]), float(t.z)]
        res.floor_valid = True
        items = [(c, x, y, h / 2, h) for c, x, y, h, s in self.objects.values() if s == 'floor']
        if gh.request.detect_bins:
            items += [('bin_' + b, x, y, 0.15, 0.30) for b, (x, y) in self.bins.items()]
        for cls, x, y, z, h in items:
            p = rotate_inv(q, (x - t.x, y - t.y, z - t.z))
            if p[2] <= 0.02 or math.hypot(p[0], p[2]) > RANGE or abs(math.atan2(p[0], p[2])) > HFOV:
                continue   # vertical field of view not checked: the URDF camera pitch is 41 deg off (docs 4.4)
            d = Detection(object_class=cls, position=_point(p), height=float(h), confidence=0.9)
            res.detections.append(d)
        time.sleep(0.2)
        gh.succeed()
        return res

    # ---- executors ------------------------------------------------------------------------------------------
    def move_gripper(self, position):
        if not self.gripper.wait_for_server(timeout_sec=5.0):
            return False
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = ['gripper_left_joint']
        pt = JointTrajectoryPoint(positions=[position], velocities=[0.0])
        pt.time_from_start.sec = 1
        g.trajectory.points.append(pt)
        f = self.gripper.send_goal_async(g)
        end = time.time() + 5
        while not f.done() and time.time() < end:
            time.sleep(0.02)
        if not f.done() or not f.result().accepted:
            return False
        r = f.result().get_result_async()
        while not r.done() and time.time() < end + 3:
            time.sleep(0.02)
        return r.done() and r.result().status == GoalStatus.STATUS_SUCCEEDED

    def to_map(self, pose):
        with self.lock:
            x, y, yaw = self.pose
        px, py = pose.position.x, pose.position.y
        return x + math.cos(yaw) * px - math.sin(yaw) * py, y + math.sin(yaw) * px + math.cos(yaw) * py

    def execute_pick(self, gh):
        res = ExecutePick.Result()
        mx, my = self.to_map(gh.request.object_pose.pose)
        name = min((k for k, o in self.objects.items() if o[4] == 'floor'),
                   key=lambda k: math.hypot(self.objects[k][1] - mx, self.objects[k][2] - my), default=None)
        if name is None or math.hypot(self.objects[name][1] - mx, self.objects[name][2] - my) > 0.05:
            res.fault = FaultCode(code='F20', detail='nothing there')
        elif self.scenario == 'miss' and name not in self.misses:
            self.misses.add(name)
            self.move_gripper(GRIP_CLOSED)
            res.fault = FaultCode(code='F21', detail='missed (scenario)')
        else:
            self.objects[name][4] = 'held'
            self.held = name
            res.success = self.move_gripper(0.0)   # jaws stopped by the object
        time.sleep(0.3)
        gh.succeed()
        return res

    def execute_place(self, gh):
        res = ExecutePlace.Result()
        name = self.held
        if name and BIN_OF[self.objects[name][0]] == gh.request.bin_class:
            self.move_gripper(GRIP_OPEN)
            self.objects[name][4] = 'placed'
            self.held = None
            res.success = True
        else:
            res.fault = FaultCode(code='F30', detail='wrong bin')
        time.sleep(0.3)
        gh.succeed()
        return res

    # ---- mission monitor ------------------------------------------------------------------------------------
    def on_event(self, m):
        name = 'HW' if m.machine == MissionEvent.MACHINE_HARDWARE else 'MS'
        frm = STATES.get(m.from_state, '?') if name == 'MS' else m.from_state
        to = STATES.get(m.to_state, '?') if name == 'MS' else m.to_state
        line = f'{name} {frm} -> {to}  {m.reason}'
        self.events.append((name, m.reason.split(':')[0], line))
        print(f'  {line}', flush=True)


def _point(p):
    from geometry_msgs.msg import Point
    return Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--scenario', default='normal', choices=['normal', 'miss', 'stuck'])
    ap.add_argument('--timeout', type=float, default=300.0)
    args = ap.parse_args()
    rclpy.init()
    w = World(args.scenario)
    ex = MultiThreadedExecutor(num_threads=8)
    ex.add_node(w)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    ok = False
    try:
        print(f'scenario {args.scenario}: closing the gripper, waiting for the hardware state machine', flush=True)
        w.move_gripper(GRIP_CLOSED)
        end = time.time() + 30
        while (w.hw is None or w.hw.state != HwState.IDLE) and time.time() < end:
            time.sleep(0.2)
        time.sleep(1.0)
        if not w.hw_start.wait_for_service(timeout_sec=5.0):
            print('[FAIL] /hw/start not available')
            return 1
        f = w.hw_start.call_async(Trigger.Request())
        while not f.done():
            time.sleep(0.05)
        print(f'/hw/start: {f.result().success} {f.result().message}', flush=True)
        end = time.time() + args.timeout
        while time.time() < end:
            m = w.mission
            if m and m.state == MissionState.DONE:
                ok = m.objects_placed == 3
                break
            if m and m.state == MissionState.FAULT and not m.recoverable:
                break
            time.sleep(0.2)
        m = w.mission
        rows = [r for n, r, _ in w.events if n == 'MS' and not r.startswith('act/')]
        print(f'\nrows: {" ".join(rows)}')
        print(f'final: {STATES.get(m.state, "?") if m else "?"}, placed {m.objects_placed if m else 0}/3, '
              f'line "{m.state_line if m else ""}"')
        expect = {'miss': 'C8', 'stuck': 'K6'}.get(args.scenario)
        if expect and expect not in rows:
            print(f'[FAIL] row {expect} expected in scenario {args.scenario}')
            ok = False
        print('[PASS]' if ok else '[FAIL]')
        return 0 if ok else 1
    finally:
        ex.shutdown()
        w.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
