#!/usr/bin/env python3
"""Receive a planned path and drive it with our Pure Pursuit (pp_controller.py) on the robot.

Inputs (either one):
  action  /follow_path  (nav2_msgs/FollowPath): the interface logicat_mission's path_tracker uses with Nav2's
          controller_server: result, feedback (remaining_path_length, distance_to_goal), cancel; a new goal
          replaces the running one
  topic   /pp_path      (nav_msgs/Path, driven in mode FollowPath; an empty path stops the robot; the outcome is
          published on /pp_status as text)
Output:   /cmd_vel_smoothed  (geometry_msgs/TwistStamped) -> collision_monitor -> /cmd_vel

Driving modes, chosen by the goal's controller_id / goal_checker_id as logicat_mission sends them
(logicat_mission/config/mission.yaml path_tracker, main 2026-12-09):
  controller_id FollowPath   forward at --speed (0.20 m/s)            normal: viewpoints, most of the way
  controller_id Approach     forward at --approach-speed (0.04 m/s)   last 0.30 m before an object or bin
  controller_id Reverse      backward at --reverse-speed (0.05 m/s), facing along the poses   back out the way in
  goal_checker_id precise_goal_checker   end within 2 cm, then turn in place to the last pose's heading (0.05 rad)
  anything else                          end within 3 cm, heading not turned to
The mission re-sends the same path with controller_id Approach 0.30 m before the end: the new goal carries on
from where the robot is on the path (nearest point over the whole path, no new turn in place).

Every control step (50 Hz):
  pose  = last AMCL fix (/amcl_pose) + odom motion since that fix (TF odom -> base_footprint), the pose source
          of the 2026-12-04 tests ("amcl+dr"); TF map -> base_footprint until the first fix
  (v,w) = PurePursuit.step(pose) on the path resampled to 1 cm (Reverse: with the heading turned by 180 deg and
          v negated)
It stops the robot (zero command) and ends the path when:
  succeeded   at the path end (and at the heading with precise_goal_checker)
  aborted     lateral error > --max-error, odom/TF older than --data-timeout, no progress for --stall-time while
              driving, turn in place not finished in --turn-timeout, end heading not reached in --align-timeout,
              or over the time budget
  canceled    action cancel, empty /pp_path, or Ctrl+C

  python3 tools/pp_follower.py
  python3 tools/pp_follower.py --ld 0.12 --speed 0.20 --no-action      # topic /pp_path only
"""
import argparse
import math
import sys
import threading
import time
from pathlib import Path as FsPath

import numpy as np

sys.path.insert(0, str(FsPath(__file__).resolve().parent))
from pp_controller import STEP, PPParams, PurePursuit  # noqa: E402

import rclpy  # noqa: E402
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped  # noqa: E402
from nav2_msgs.action import FollowPath  # noqa: E402
from nav_msgs.msg import Path  # noqa: E402
from rclpy.action import ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.time import Time  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402

R = FollowPath.Result


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def resample(xy, step=STEP):
    seg = np.hypot(*np.diff(xy, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-6])          # drop repeated points
    xy, seg = xy[keep], seg[keep[1:]]
    s = np.concatenate([[0], np.cumsum(seg)])
    n = max(2, int(s[-1] / step) + 1)
    si = np.linspace(0, s[-1], n)
    return np.column_stack([np.interp(si, s, xy[:, 0]), np.interp(si, s, xy[:, 1])])


class Mode:
    def __init__(self, name, speed, reverse, align, goal_tol):
        self.name, self.speed, self.reverse, self.align, self.goal_tol = name, speed, reverse, align, goal_tol


class Job:
    """One path being driven."""

    def __init__(self, jid, xy, goal_yaw, mode, base, source, pose):
        self.id, self.xy, self.goal_yaw, self.mode, self.source = jid, xy, goal_yaw, mode, source
        p = PPParams(**{**base.__dict__, 'v': mode.speed, 'v_min': min(base.v_min, mode.speed),
                        'goal_tol': mode.goal_tol})
        self.pp = PurePursuit(xy, p)
        d = np.gradient(xy, axis=0)
        self.hd = np.arctan2(d[:, 1], d[:, 0])
        self.idx = 0
        if pose is not None:
            # carry on from where the robot is (the mission re-sends the same path to switch to Approach)
            i0 = int(np.argmin(np.hypot(xy[:, 0] - pose[0], xy[:, 1] - pose[1])))
            self.idx = self.pp.idx = i0
            if i0 * STEP > 0.05:
                self.pp.rotating = False
        self.length = (len(xy) - 1) * STEP
        self.t0 = time.monotonic()
        self.budget = 30.0 + 3.0 * self.length / max(mode.speed, 0.02)
        self.mark = None              # (time, s) for the stall check
        self.result = None            # (ok, code, text) once finished
        self.phase = 'drive'          # drive -> align (turn to the end heading) -> done
        self.t_align = None
        self.lat = 0.0
        self.s = self.idx * STEP
        self.err = []

    def error(self, x, y):
        """Lateral error (m, + = left of the path) and distance along the path, forward-only search."""
        lo, hi = max(0, self.idx - 20), min(len(self.xy), self.idx + 150)
        i = lo + int(np.argmin(np.hypot(self.xy[lo:hi, 0] - x, self.xy[lo:hi, 1] - y)))
        self.idx = max(self.idx, i)
        h = self.hd[i]
        dx, dy = x - self.xy[i, 0], y - self.xy[i, 1]
        return -math.sin(h) * dx + math.cos(h) * dy, i * STEP + math.cos(h) * dx + math.sin(h) * dy


class PPFollower(Node):
    def __init__(self, a):
        super().__init__('pp_follower')
        self.a = a
        self.base = PPParams(v=a.speed, ld=a.ld, wheel_max=a.wheel_max)
        self.modes = {
            'FollowPath': Mode('FollowPath', a.speed, False, False, 0.03),
            'Approach': Mode('Approach', a.approach_speed, False, False, 0.02),
            'Reverse': Mode('Reverse', a.reverse_speed, True, False, 0.02),
        }
        self.cb = ReentrantCallbackGroup()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.lock = threading.Lock()
        self.job = None
        self.next_id = 0
        self.stop_left = 0                       # zero commands still to send after a path ended
        self.fixes, self.pending = [], []        # AMCL fixes paired with the odom pose at the fix time
        self.pub_cmd = self.create_publisher(TwistStamped, a.cmd_topic, 10)
        self.pub_status = self.create_publisher(String, '/pp_status', 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE), callback_group=self.cb)
        self.create_subscription(Path, a.path_topic, self.on_path, 10, callback_group=self.cb)
        if not a.no_action:
            self.server = ActionServer(self, FollowPath, a.action, execute_callback=self.execute,
                                       goal_callback=lambda _: GoalResponse.ACCEPT,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.cb)
        self.create_timer(1.0 / a.rate, self.step, callback_group=self.cb)
        self.get_logger().info(
            f'pp_follower: {self.base.describe()}, wheel_max {a.wheel_max:.2f}; FollowPath {a.speed:.2f} m/s, '
            f'Approach {a.approach_speed:.2f} m/s, Reverse {a.reverse_speed:.2f} m/s; path in: '
            f'{"" if a.no_action else a.action + " (action), "}{a.path_topic} (topic); out: {a.cmd_topic}')

    # ---- pose: last AMCL fix + odom motion since it ------------------------------------------------------
    def lookup(self, parent, child, t=None):
        try:
            tr = self.tf_buffer.lookup_transform(parent, child, Time() if t is None else Time(seconds=t))
        except Exception:  # noqa: BLE001 - not there (yet)
            return None
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        return tr.transform.translation.x, tr.transform.translation.y, quat_yaw(tr.transform.rotation), st

    def on_amcl(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.pending.append((t, m.pose.pose.position.x, m.pose.pose.position.y, quat_yaw(m.pose.pose.orientation)))

    def pose(self):
        keep = []
        for f in self.pending:
            o = self.lookup('odom', 'base_footprint', f[0])
            if o is not None:
                self.fixes = [(*f, *o[:3])]
            elif time.time() - f[0] < 2.0:
                keep.append(f)
        self.pending = keep
        o = self.lookup('odom', 'base_footprint')
        if o is None:
            return None
        if not self.fixes:
            m = self.lookup('map', 'base_footprint')
            return None if m is None else (m[0], m[1], m[2], o[3])
        _, ax, ay, ayaw, ox, oy, oyaw = self.fixes[-1]
        dx, dy = o[0] - ox, o[1] - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        lx, ly = c * dx - s * dy, s * dx + c * dy
        c, s = math.cos(ayaw), math.sin(ayaw)
        return ax + c * lx - s * ly, ay + s * lx + c * ly, wrap(ayaw + o[2] - oyaw), o[3]

    # ---- paths in ------------------------------------------------------------------------------------------
    def to_xy(self, msg):
        """Path message -> ((N, 2) in the map frame, heading of the last pose), or (None, error text)."""
        if len(msg.poses) == 0:
            return None, 'empty path'
        xy = np.array([[p.pose.position.x, p.pose.position.y] for p in msg.poses], dtype=float)
        gyaw = quat_yaw(msg.poses[-1].pose.orientation)
        frame = msg.header.frame_id or msg.poses[0].header.frame_id or 'map'
        if frame != 'map':
            t = self.lookup('map', frame)
            if t is None:
                return None, f'no TF map -> {frame}'
            c, s = math.cos(t[2]), math.sin(t[2])
            xy = np.column_stack([t[0] + c * xy[:, 0] - s * xy[:, 1], t[1] + s * xy[:, 0] + c * xy[:, 1]])
            gyaw = wrap(gyaw + t[2])
        if len(xy) < 2 or np.sum(np.hypot(*np.diff(xy, axis=0).T)) < 1e-3:
            return (np.vstack([xy[-1:], xy[-1:]]), gyaw), None    # zero-length path: only the end heading
        return (resample(xy), gyaw), None

    def mode_for(self, controller_id, goal_checker_id):
        m = self.modes.get(controller_id or 'FollowPath')
        if m is None:
            self.get_logger().warning(f'unknown controller_id "{controller_id}": driving as FollowPath')
            m = self.modes['FollowPath']
        precise = goal_checker_id == self.a.precise_checker
        return Mode(m.name, m.speed, m.reverse, precise, 0.02 if precise else m.goal_tol)

    def start(self, path, mode, source):
        xy, gyaw = path
        with self.lock:
            if self.job is not None and self.job.result is None:
                self.job.result = (False, 0, 'replaced by a new path')
                self.get_logger().info(f'path {self.job.id}: replaced by a new path')
            self.next_id += 1
            self.job = Job(self.next_id, xy, gyaw, mode, self.base, source, self.pose())
            self.stop_left = 0
            self.get_logger().info(
                f'path {self.next_id} from {source}: {self.job.length:.2f} m, mode {mode.name} {mode.speed:.2f} m/s'
                f'{" backward" if mode.reverse else ""}, goal {mode.goal_tol * 100:.0f} cm'
                f'{f" + heading {math.degrees(gyaw):.0f} deg" if mode.align else ""}'
                f'{f", starting {self.job.s:.2f} m along" if self.job.s > 0.05 else ""}')
            return self.job

    def on_path(self, msg):
        path, why = self.to_xy(msg)
        if path is None:
            with self.lock:
                if self.job is not None and self.job.result is None:
                    self.job.result = (False, 0, 'canceled (empty path)')
                    self.pub_status.publish(String(data=f'path {self.job.id}: canceled (empty path)'))
                self.halt()
            self.get_logger().info(f'{self.a.path_topic}: {why} -> stop')
            return
        self.start(path, self.modes['FollowPath'], self.a.path_topic)

    def execute(self, gh):
        res = R()
        path, why = self.to_xy(gh.request.path)
        if path is None:
            res.error_code, res.error_msg = R.INVALID_PATH, why
            gh.abort()
            return res
        job = self.start(path, self.mode_for(gh.request.controller_id, gh.request.goal_checker_id), 'action')
        fb = FollowPath.Feedback()
        last_fb = 0.0
        while rclpy.ok():
            if gh.is_cancel_requested:
                with self.lock:
                    if job.result is None:
                        job.result = (False, 0, 'canceled')
                        self.get_logger().info(f'path {job.id}: canceled')
                self.halt()
                gh.canceled()
                return res
            if job.result is not None:
                break
            now = time.monotonic()
            if now - last_fb > 0.1:
                last_fb = now
                t = fb.tracking_feedback
                t.position_tracking_error = float(abs(job.lat))
                t.current_path_index = int(job.idx)
                t.remaining_path_length = float(max(0.0, job.length - job.s)) if job.phase == 'drive' else 0.0
                t.distance_to_goal = t.remaining_path_length
                t.speed = float(abs(job.pp.last.get('v', 0.0)))
                gh.publish_feedback(fb)
            time.sleep(0.01)
        ok, code, text = job.result
        if ok:
            gh.succeed()
        else:
            res.error_code, res.error_msg = code or R.UNKNOWN, text
            gh.abort()
        return res

    # ---- control loop --------------------------------------------------------------------------------------
    def send(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub_cmd.publish(m)

    def halt(self):
        self.stop_left = 5

    def finish(self, job, ok, code, text):
        job.result = (ok, code, text)
        e = np.array(job.err) if job.err else np.zeros(1)
        msg = (f'path {job.id} ({job.mode.name}): {text} after {time.monotonic() - job.t0:.1f} s, '
               f'{job.s:.2f}/{job.length:.2f} m, lateral RMSE {np.sqrt(np.mean(e ** 2)) * 100:.2f} cm, '
               f'max {np.max(np.abs(e)) * 100:.2f} cm')
        (self.get_logger().info if ok else self.get_logger().warning)(msg)
        self.pub_status.publish(String(data=msg))
        self.halt()

    def step(self):
        try:
            self._step()
        except Exception as e:  # noqa: BLE001 - never leave the robot driving on an unexpected error
            self.get_logger().error(f'control step failed: {e!r} -> stop')
            with self.lock:
                if self.job is not None and self.job.result is None:
                    self.job.result = (False, R.UNKNOWN, f'aborted(error: {e!r})')
            self.halt()
            self.send(0.0, 0.0)

    def _step(self):
        a = self.a
        with self.lock:
            job = self.job
            if job is None or job.result is not None:
                if self.stop_left > 0:
                    self.stop_left -= 1
                    self.send(0.0, 0.0)
                return
            p = self.pose()
            if p is None:
                if time.monotonic() - job.t0 > a.data_timeout + 2.0:
                    self.finish(job, False, R.TF_ERROR, 'aborted(no_pose: TF odom/map -> base_footprint)')
                return
            x, y, yaw, stamp = p
            age = time.time() - stamp
            if age > a.data_timeout:
                self.finish(job, False, R.TF_ERROR, f'aborted(no_robot_data_{age:.1f}s)')
                return
            now = time.monotonic()
            if job.phase == 'align':                 # turn in place to the end heading
                err = wrap(job.goal_yaw - yaw)
                if abs(err) <= a.yaw_tol:
                    self.finish(job, True, 0, f'succeeded (heading off {math.degrees(err):+.1f} deg)')
                elif now - job.t_align > a.align_timeout:
                    self.finish(job, False, R.FAILED_TO_MAKE_PROGRESS,
                                f'aborted(end_heading_not_reached_{math.degrees(err):+.0f}deg)')
                else:
                    w = math.copysign(min(a.align_w, max(a.align_w_min, 1.5 * abs(err))), err)
                    self.send(0.0, w)
                return
            if job.mode.reverse:                    # drive backward: the path seen from the robot's rear
                v, w = job.pp.step(x, y, wrap(yaw + math.pi))
                v = -v
            else:
                v, w = job.pp.step(x, y, yaw)
            job.lat, job.s = job.error(x, y)
            job.err.append(job.lat)
            if job.pp.done:
                if job.mode.align:
                    job.phase, job.t_align = 'align', now
                    self.send(0.0, 0.0)
                else:
                    self.finish(job, True, 0, 'succeeded')
                return
            if abs(job.lat) > a.max_error:
                self.finish(job, False, R.NO_VALID_CONTROL, f'aborted(lateral_error_{abs(job.lat):.2f}m)')
                return
            if job.pp.rotating or job.mark is None or job.s > job.mark[1] + 0.02:
                job.mark = (now, job.s)
            elif now - job.mark[0] > max(a.stall_time, 0.03 / max(job.mode.speed, 0.01)) and abs(v) > 0.005:
                self.finish(job, False, R.FAILED_TO_MAKE_PROGRESS, 'aborted(stalled)')
                return
            if job.pp.rotating and now - job.t0 > a.turn_timeout:
                self.finish(job, False, R.FAILED_TO_MAKE_PROGRESS, 'aborted(turn_in_place_blocked)')
                return
            if now - job.t0 > job.budget:
                self.finish(job, False, R.CONTROLLER_TIMED_OUT, 'timeout')
                return
            self.send(v, w)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--ld', type=float, default=0.12, help='Pure Pursuit lookahead [m]')
    ap.add_argument('--speed', type=float, default=0.20, help='FollowPath speed [m/s]')
    ap.add_argument('--approach-speed', type=float, default=0.04, help='Approach speed [m/s] (team Approach vx_max)')
    ap.add_argument('--reverse-speed', type=float, default=0.05, help='Reverse speed [m/s] (team retreat_speed)')
    ap.add_argument('--wheel-max', type=float, default=0.23, help='max wheel speed [m/s], 0 = off')
    ap.add_argument('--precise-checker', default='precise_goal_checker',
                    help='goal_checker_id that asks for 2 cm and the end heading')
    ap.add_argument('--yaw-tol', type=float, default=0.05, help='end heading tolerance [rad] (team precise checker)')
    ap.add_argument('--align-w', type=float, default=0.4, help='max turn rate for the end heading [rad/s]')
    ap.add_argument('--align-w-min', type=float, default=0.12, help='min turn rate for the end heading [rad/s]')
    ap.add_argument('--align-timeout', type=float, default=10.0, help='abort if the end heading takes longer [s]')
    ap.add_argument('--rate', type=float, default=50.0, help='control rate [Hz]')
    ap.add_argument('--max-error', type=float, default=0.20, help='abort above this lateral error [m]')
    ap.add_argument('--data-timeout', type=float, default=1.0, help='abort if odom/TF is older than this [s]')
    ap.add_argument('--stall-time', type=float, default=3.0, help='abort after this long without progress [s]')
    ap.add_argument('--turn-timeout', type=float, default=15.0, help='abort if the start turn takes longer [s]')
    ap.add_argument('--action', default='/follow_path', help='FollowPath action name')
    ap.add_argument('--no-action', action='store_true', help='no action server (topic input only)')
    ap.add_argument('--path-topic', default='/pp_path')
    ap.add_argument('--cmd-topic', default='/cmd_vel_smoothed', help='collision_monitor input')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = PPFollower(a)
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(node)
    try:
        ex.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            for _ in range(5):                   # make sure the robot stops
                node.send(0.0, 0.0)
                time.sleep(0.02)
        except Exception:  # noqa: BLE001 - shutting down
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
