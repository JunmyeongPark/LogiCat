#!/usr/bin/env python3
"""Drive one path in a chosen Nav2 driving mode without the state machine, and measure where the robot stops.

Modes (docs/state-machine-design.md 4.3, 4.7; ids as in logicat_mission/config/mission.yaml):
  normal    FollowPath + general_goal_checker + progress_checker
  approach  Approach + precise_goal_checker + approach_progress_checker
  mission   normal until the remaining path or the straight distance to the goal is --switch (0.30 m), then
            approach for the rest of the same path: a new FollowPath goal replaces the running one, as
            path_tracker does. If normal ends first (its checker accepts 0.25 m), approach is sent after it.
The path comes from /compute_path_to_pose (planner_id --planner, default GridBased) starting at the robot.
The stop error is measured on map -> base_link 1.5 s after the end: distance, along / across the goal heading
(+ = past the goal / to its left), yaw.

  nav_mode.py ahead D [--mode M]          goal D m straight ahead, same heading (LiDAR lane ahead >= D + 0.15 m)
  nav_mode.py to X Y YAW_DEG [--mode M]   goal on the map, at most 2.5 m away
  nav_mode.py backup D SPEED              /backup D m at SPEED m/s; distance and speed from /odom (cruise =
                                          middle 60 % of the move). LiDAR lane behind must be >= D + 0.10 m,
                                          but the LiDAR cannot see +-19 deg behind: a person watches.
  nav_mode.py plan X Y YAW_DEG [--repeat N]   planning only (no motion): planning time and path length
Options: --timeout S (60), --csv FILE (append one line per run), --switch D (0.30), --planner ID (GridBased),
  --stop-margin M (cancel when a scan point outside the footprint comes closer than M; 0.02 m),
  --skip-scan-check (mock tests without /scan only), --label TEXT (CSV column).
Safety: the time limit, the LiDAR margin and Ctrl+C cancel the goal (killing `ros2 action send_goal` does not).
Run it on the Pi next to Nav2 (Wi-Fi delay):   python3 ~/LogiCat/src/tools/dev/nav_mode.py ahead 0.5 --mode mission
"""
import argparse
import math
import os
import signal
import statistics
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import BackUp, ComputePathToPose, FollowPath
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

FRONT, REAR, HALF_WIDTH, SCAN_X = 0.100, -0.210, 0.158, -0.024  # Nav2 footprint (nav2.yaml), LiDAR x in base_link
MODES = {
    'normal': ('FollowPath', 'general_goal_checker', 'progress_checker'),
    'approach': ('Approach', 'precise_goal_checker', 'approach_progress_checker'),
}
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'aborted',
          GoalStatus.STATUS_CANCELED: 'canceled'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def scan_points(msg):
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min < r < msg.range_max:
            a = msg.angle_min + i * msg.angle_increment
            yield SCAN_X + r * math.cos(a), r * math.sin(a)


def lanes(msg, rear_half=False):
    """Free distance ahead of the front edge and behind the rear edge within the robot's width, and the smallest
    distance from the footprint to any scan point outside it (points inside are the robot: the arm base).
    rear_half: the gap counts only points behind the wheel axle (backing away from what is in front)."""
    front = rear = gap = math.inf
    for x, y in scan_points(msg):
        if abs(y) <= HALF_WIDTH + 0.02:
            if x > FRONT:
                front = min(front, x - FRONT)
            elif x < REAR:
                rear = min(rear, REAR - x)
        dx, dy = max(REAR - x, 0.0, x - FRONT), max(abs(y) - HALF_WIDTH, 0.0)
        if (dx > 0.0 or dy > 0.0) and not (rear_half and x > 0.0):
            gap = min(gap, math.hypot(dx, dy))
    return front, rear, gap


def path_length(path, start=0):
    p = path.poses
    return sum(math.hypot(p[i + 1].pose.position.x - p[i].pose.position.x,
                          p[i + 1].pose.position.y - p[i].pose.position.y) for i in range(start, len(p) - 1))


class Runner:
    def __init__(self, args):
        self.args = args
        self.node = rclpy.create_node('nav_mode')
        self.tf = Buffer()
        TransformListener(self.tf, self.node)
        self.scan = None
        self.odom = []  # (t, x, y, vx) from /odom
        self.node.create_subscription(LaserScan, '/scan', self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, '/odom', self._on_odom, qos_profile_sensor_data)
        self.plan_client = ActionClient(self.node, ComputePathToPose, 'compute_path_to_pose')
        self.follow_client = ActionClient(self.node, FollowPath, 'follow_path')
        self.backup_client = ActionClient(self.node, BackUp, 'backup')
        self.stop_reason = None
        self.feedback = None
        self.rear_half = False      # backup: the LiDAR margin looks behind the axle only
        self.switching = False      # mission: the APPROACH goal was sent, its handle not yet back
        self.switch_handle = None   # mission: handle of the APPROACH goal that replaced the NORMAL one

    def _on_scan(self, msg):
        self.scan = msg

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        self.odom.append((time.monotonic(), p.x, p.y, msg.twist.twist.linear.x))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def pose(self, frame='map'):
        for _ in range(20):  # the newest transforms of a chain can be momentarily out of step: retry
            try:
                t = self.tf.lookup_transform(frame, 'base_link', rclpy.time.Time())
                return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
            except Exception:  # noqa: BLE001
                rclpy.spin_once(self.node, timeout_sec=0.02)
        t = self.tf.lookup_transform(frame, 'base_link', rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def wait_ready(self, client, name):
        deadline = time.monotonic() + 10.0
        start = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                start = self.pose()
            except Exception:  # noqa: BLE001
                continue
            if self.scan is not None or self.args.skip_scan_check:
                break
        if start is None:
            raise SystemExit('ERROR: map -> base_link TF 없음 (Cartographer?)')
        if self.scan is None and not self.args.skip_scan_check:
            raise SystemExit('ERROR: /scan 수신 없음')
        if not client.wait_for_server(timeout_sec=10.0):
            raise SystemExit(f'ERROR: {name} 액션 서버 없음 (Nav2?)')
        return start

    def guard(self):
        """LiDAR margin check while moving; returns a stop reason or None."""
        if self.args.skip_scan_check or self.scan is None:
            return None
        _, _, gap = lanes(self.scan, self.rear_half)
        if gap < self.args.stop_margin:
            return f'LiDAR: 몸 밖 가장 가까운 점 {gap:.3f} m < {self.args.stop_margin:.3f} m'
        return None

    def run_goal(self, client, goal, limit, on_feedback=None, moving=True):
        """Send a goal and wait; cancel on time limit, LiDAR margin (moving), Ctrl+C or SIGTERM."""
        send = client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self.node, send, timeout_sec=10.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            return None, 'rejected', 0.0
        return self.wait_handle(handle, limit, moving=moving)

    def wait_handle(self, handle, limit, t0=None, moving=True):
        """Returns (result future, why, seconds). why 'switched': in mission mode the APPROACH goal replaced this
        one (the server aborts the old goal); the first value is then the new goal's handle."""
        result = handle.get_result_async()
        t0 = t0 or time.monotonic()
        reason = None
        try:
            while True:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if self.switch_handle is not None:
                    new, self.switch_handle, self.switching = self.switch_handle, None, False
                    return new, 'switched', time.monotonic() - t0
                if result.done() and not self.switching:
                    break
                if time.monotonic() - t0 > limit:
                    reason = 'timeout'
                elif moving:
                    reason = self.guard()
                if reason:
                    break
        except KeyboardInterrupt:
            reason = 'Ctrl+C'
        if reason:
            self.stop_reason = reason
            print(f'{reason}: 목표 취소')
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
            end = time.monotonic() + 3.0
            while self.switching and self.switch_handle is None and time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)  # an APPROACH goal on its way must go too
            if self.switch_handle is not None:
                handle, result = self.switch_handle, self.switch_handle.get_result_async()
                self.switch_handle, self.switching = None, False
                cancel = handle.cancel_goal_async()
                rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
            rclpy.spin_until_future_complete(self.node, result, timeout_sec=5.0)
        return result, None, time.monotonic() - t0


def describe(result):
    if result is None or not result.done():
        return 'unknown', ''
    r = result.result()
    err = f'error {r.result.error_code}: {r.result.error_msg}' if r.result.error_code else ''
    return STATUS.get(r.status, str(r.status)), err


def compute_path(run, gx, gy, gth):
    goal = ComputePathToPose.Goal()
    goal.goal.header.frame_id = 'map'  # stamp 0 = latest TF (map -> odom over Wi-Fi may lag, nav_step.py)
    goal.goal.pose.position.x, goal.goal.pose.position.y = gx, gy
    goal.goal.pose.orientation.z, goal.goal.pose.orientation.w = math.sin(gth / 2), math.cos(gth / 2)
    goal.planner_id = run.args.planner
    goal.use_start = False
    t0 = time.monotonic()
    result, why, _ = run.run_goal(run.plan_client, goal, 10.0, moving=False)
    wall = time.monotonic() - t0
    status, err = describe(result)
    if why or status != 'succeeded':
        return None, wall, f'{why or status} {err}'.strip(), None
    r = result.result().result
    return r.path, wall, '', r.planning_time.sec + r.planning_time.nanosec * 1e-9


def stop_error(run, gx, gy, gth):
    x, y, th = run.pose()
    dx, dy = x - gx, y - gy
    along = dx * math.cos(gth) + dy * math.sin(gth)
    across = -dx * math.sin(gth) + dy * math.cos(gth)
    return math.hypot(dx, dy), along, across, wrap(th - gth), (x, y, th)


def csv_append(run, fields):
    if not run.args.csv:
        return
    new = not os.path.exists(run.args.csv)
    with open(run.args.csv, 'a') as f:
        if new:
            f.write(','.join(k for k, _ in fields) + '\n')
        f.write(','.join(str(v) for _, v in fields) + '\n')


def drive(run, gx, gy, gth, start):
    a = run.args
    x0, y0, th0 = start
    print(f'시작 ({x0:+.3f}, {y0:+.3f}, {math.degrees(th0):+.1f}°) -> 목표 ({gx:+.3f}, {gy:+.3f}, '
          f'{math.degrees(gth):+.1f}°), 모드 {a.mode}, 제한 {a.timeout:.0f} s, epoch {time.time():.2f}')
    path, wall, err, plan_t = compute_path(run, gx, gy, gth)
    if path is None:
        print(f'경로 계산 실패: {err} ({wall:.2f} s)')
        return 1
    length = path_length(path)
    print(f'경로 {len(path.poses)}점, {length:.2f} m, 계산 {plan_t:.3f} s (planner_server), 왕복 {wall:.2f} s')

    phases = []  # (mode, seconds)
    mode = 'normal' if a.mode in ('normal', 'mission') else 'approach'
    if a.mode == 'mission' and min(length, math.hypot(gx - x0, gy - y0)) <= a.switch:
        mode = 'approach'
    state = {'mode': mode, 'switch_at': None, 'switch_across': math.nan, 'switch_dyaw': math.nan}

    def follow_goal(m):
        g = FollowPath.Goal()
        g.path = path
        g.controller_id, g.goal_checker_id, g.progress_checker_id = MODES[m]
        return g

    def on_feedback(fb):
        run.feedback = fb.feedback.tracking_feedback
        left = min(run.feedback.remaining_path_length, run.feedback.distance_to_goal)
        if a.mode == 'mission' and state['mode'] == 'normal' and state['switch_at'] is None and left <= a.switch:
            state['switch_at'] = left
            try:  # offset from the goal line at the switch (map frame)
                xs, ys, ths = run.pose()
                state['switch_across'] = -(xs - gx) * math.sin(gth) + (ys - gy) * math.cos(gth)
                state['switch_dyaw'] = wrap(ths - gth)
            except Exception:  # noqa: BLE001
                pass
            run.switching = True
            send = run.follow_client.send_goal_async(follow_goal('approach'))
            send.add_done_callback(lambda f: setattr(run, 'switch_handle', f.result()))

    t_start = time.monotonic()
    send = run.follow_client.send_goal_async(follow_goal(mode), feedback_callback=on_feedback)
    rclpy.spin_until_future_complete(run.node, send, timeout_sec=10.0)
    handle = send.result()
    if handle is None or not handle.accepted:
        print('ERROR: follow_path 목표가 거절됨')
        return 1
    result, why, dt = run.wait_handle(handle, a.timeout, t_start)
    if why == 'switched':
        new_handle = result
        phases.append((mode, dt))
        print(f'  남은 거리 {state["switch_at"]:.3f} m에서 APPROACH로 바꿈 ({dt:.1f} s), 그때 목표선 좌우 '
              f'{state["switch_across"] * 100:+.1f} cm, 방향 {math.degrees(state["switch_dyaw"]):+.1f}°')
        mode = state['mode'] = 'approach'
        if not new_handle.accepted:
            print('ERROR: approach 목표가 거절됨')
            return 1
        result, _, _ = run.wait_handle(new_handle, a.timeout, t_start)
    elif a.mode == 'mission' and mode == 'normal' and run.stop_reason is None and describe(result)[0] == 'succeeded':
        # NORMAL's checker (0.25 m) accepted before the switch distance was seen: finish with APPROACH.
        phases.append((mode, dt))
        state['switch_at'] = -1.0
        print(f'  NORMAL이 바꾸기 전에 성공함 ({dt:.1f} s): APPROACH를 이어서 보냄')
        mode = state['mode'] = 'approach'
        result, why, _ = run.run_goal(run.follow_client, follow_goal('approach'), a.timeout - dt)
        if why:
            print(f'ERROR: approach 목표 {why}')
            return 1
    elapsed = time.monotonic() - t_start
    phases.append((mode, elapsed - sum(p[1] for p in phases)))
    status, err = describe(result)
    end_now = stop_error(run, gx, gy, gth)
    run.spin(1.5)  # let the robot settle and TF catch up
    dist, along, across, dyaw, (x1, y1, th1) = stop_error(run, gx, gy, gth)
    print(f'결과 {status} {err}'.rstrip() + f', {elapsed:.1f} s ' +
          ' + '.join(f'{m} {s:.1f} s' for m, s in phases) + f', 끝 epoch {time.time():.2f}')
    print(f'  끝난 순간 오차 {end_now[0] * 100:.1f} cm, 1.5 s 뒤 {dist * 100:.1f} cm '
          f'(앞뒤 {along * 100:+.1f}, 좌우 {across * 100:+.1f} cm), 방향 {math.degrees(dyaw):+.2f}°')
    print(f'  끝 자세 ({x1:+.3f}, {y1:+.3f}, {math.degrees(th1):+.1f}°)')
    csv_append(run, [('epoch', f'{time.time():.2f}'), ('label', a.label), ('cmd', 'drive'), ('mode', a.mode),
                     ('goal_x', f'{gx:.3f}'), ('goal_y', f'{gy:.3f}'), ('goal_yaw_deg', f'{math.degrees(gth):.2f}'),
                     ('path_m', f'{length:.3f}'), ('plan_s', f'{plan_t:.4f}'), ('status', status),
                     ('error', err.replace(',', ';')), ('stop', run.stop_reason or ''), ('time_s', f'{elapsed:.2f}'),
                     ('switch_at', f'{state["switch_at"]:.3f}' if state['switch_at'] is not None else ''),
                     ('switch_across_cm', f'{state["switch_across"] * 100:.2f}'),
                     ('switch_dyaw_deg', f'{math.degrees(state["switch_dyaw"]):.2f}'),
                     ('err_end_cm', f'{end_now[0] * 100:.2f}'), ('err_cm', f'{dist * 100:.2f}'),
                     ('along_cm', f'{along * 100:.2f}'), ('across_cm', f'{across * 100:.2f}'),
                     ('yaw_deg', f'{math.degrees(dyaw):.3f}')])
    return 0 if status == 'succeeded' else 1


def backup(run, dist, speed):
    a = run.args
    if not (0.0 < dist <= 0.5 and 0.0 < speed <= 0.10):
        print('backup: D must be in (0, 0.5] m and SPEED in (0, 0.10] m/s')
        return 2
    run.rear_half = True
    if not a.skip_scan_check:
        _, rear, gap = lanes(run.scan, rear_half=True)
        print(f'LiDAR 뒤 여유 {rear:.2f} m (보이는 부분만, 뒤 ±19°는 안 보임), 바퀴축 뒤 몸 밖 최근접 {gap:.2f} m')
        if rear < dist + 0.10:
            print(f'중단: 뒤 여유가 {dist + 0.10:.2f} m보다 짧음')
            return 1
    x0, y0, th0 = run.pose()
    run.odom.clear()
    run.spin(0.3)
    if not run.odom:
        print('ERROR: /odom 수신 없음')
        return 1
    o0 = run.odom[-1]
    goal = BackUp.Goal()
    goal.target.x = dist  # BackUp drives backward whatever the sign (back_up.cpp)
    goal.speed = speed
    limit = min(a.timeout, dist / speed * 2.0 + 5.0)
    goal.time_allowance.sec = int(math.ceil(limit))
    print(f'시작 ({x0:+.3f}, {y0:+.3f}, {math.degrees(th0):+.1f}°), 후진 {dist:.2f} m @ {speed:.3f} m/s, '
          f'제한 {limit:.0f} s, epoch {time.time():.2f}')
    t0 = time.monotonic()
    result, why, elapsed = run.run_goal(run.backup_client, goal, limit + 2.0)
    status, err = describe(result)
    if why:
        status = why
    run.spin(1.5)
    x1, y1, th1 = run.pose()
    o1 = run.odom[-1]
    moving = [s for s in run.odom if s[0] >= t0 and abs(s[3]) > 0.002]
    odom_dist = math.hypot(o1[1] - o0[1], o1[2] - o0[2])
    cruise = peak = math.nan
    if len(moving) >= 5:
        ta, tb = moving[0][0], moving[-1][0]
        mid = [abs(s[3]) for s in moving if ta + 0.2 * (tb - ta) <= s[0] <= tb - 0.2 * (tb - ta)]
        cruise = statistics.median(mid) if mid else math.nan
        peak = max(abs(s[3]) for s in moving)
    map_dist = math.hypot(x1 - x0, y1 - y0)
    print(f'결과 {status} {err}'.rstrip() + f', {elapsed:.1f} s, 끝 epoch {time.time():.2f}')
    print(f'  odom 이동 {odom_dist * 100:.1f} cm, 지도 이동 {map_dist * 100:.1f} cm, 방향 변화 '
          f'{math.degrees(wrap(th1 - th0)):+.2f}°; odom 속도 순항 중앙값 {cruise:.4f} m/s, 최대 {peak:.4f} m/s')
    csv_append(run, [('epoch', f'{time.time():.2f}'), ('label', a.label), ('cmd', 'backup'), ('mode', ''),
                     ('goal_x', f'{dist:.3f}'), ('goal_y', f'{speed:.3f}'), ('goal_yaw_deg', ''), ('path_m', ''),
                     ('plan_s', ''), ('status', status), ('error', err.replace(',', ';')),
                     ('stop', run.stop_reason or ''), ('time_s', f'{elapsed:.2f}'), ('switch_at', ''),
                     ('switch_across_cm', ''), ('switch_dyaw_deg', ''), ('err_end_cm', ''), ('err_cm', f'{odom_dist * 100:.2f}'), ('along_cm', f'{map_dist * 100:.2f}'),
                     ('across_cm', f'{cruise:.4f}'), ('yaw_deg', f'{peak:.4f}')])
    return 0 if status == 'succeeded' else 1


def plan_only(run, gx, gy, gth, repeat):
    times = []
    for i in range(repeat):
        path, wall, err, plan_t = compute_path(run, gx, gy, gth)
        if path is None:
            print(f'{i + 1}: 실패 {err} ({wall:.2f} s)')
            csv_append(run, [('epoch', f'{time.time():.2f}'), ('label', run.args.label), ('cmd', 'plan'),
                             ('planner', run.args.planner), ('goal_x', gx), ('goal_y', gy),
                             ('goal_yaw_deg', math.degrees(gth)), ('status', 'failed'), ('plan_s', ''),
                             ('wall_s', f'{wall:.4f}'), ('path_m', ''), ('poses', '')])
            continue
        times.append(plan_t)
        print(f'{i + 1}: 계산 {plan_t:.4f} s, 왕복 {wall:.3f} s, {len(path.poses)}점, {path_length(path):.2f} m')
        csv_append(run, [('epoch', f'{time.time():.2f}'), ('label', run.args.label), ('cmd', 'plan'),
                         ('planner', run.args.planner), ('goal_x', gx), ('goal_y', gy),
                         ('goal_yaw_deg', math.degrees(gth)), ('status', 'succeeded'), ('plan_s', f'{plan_t:.4f}'),
                         ('wall_s', f'{wall:.4f}'), ('path_m', f'{path_length(path):.3f}'),
                         ('poses', len(path.poses))])
    if times:
        print(f'계산 시간 중앙값 {statistics.median(times):.4f} s, 최대 {max(times):.4f} s ({len(times)}/{repeat} 성공)')
    return 0 if len(times) == repeat else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=['ahead', 'to', 'backup', 'plan'])
    ap.add_argument('values', nargs='+', type=float)
    ap.add_argument('--mode', choices=['normal', 'approach', 'mission'], default='mission')
    ap.add_argument('--switch', type=float, default=0.30)
    ap.add_argument('--planner', default='GridBased')
    ap.add_argument('--timeout', type=float, default=60.0)
    ap.add_argument('--stop-margin', type=float, default=0.02)
    ap.add_argument('--repeat', type=int, default=1)
    ap.add_argument('--csv')
    ap.add_argument('--label', default='')
    ap.add_argument('--skip-scan-check', action='store_true')
    a = ap.parse_args()
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    rclpy.init()
    run = Runner(a)
    try:
        if a.cmd == 'backup':
            if len(a.values) != 2:
                ap.error('backup D SPEED')
            run.wait_ready(run.backup_client, 'backup')
            return backup(run, a.values[0], a.values[1])
        client = run.plan_client if a.cmd == 'plan' else run.follow_client
        start = run.wait_ready(client, 'compute_path_to_pose' if a.cmd == 'plan' else 'follow_path')
        run.plan_client.wait_for_server(timeout_sec=10.0)
        x0, y0, th0 = start
        if a.cmd == 'ahead':
            if len(a.values) != 1 or not 0.0 < a.values[0] <= 1.0:
                ap.error('ahead D with D in (0, 1] m')
            d = a.values[0]
            if not a.skip_scan_check:
                front, _, gap = lanes(run.scan)
                print(f'LiDAR 앞 여유 {front:.2f} m, 몸 밖 최근접 {gap:.2f} m')
                if front < d + 0.15:
                    print(f'중단: 앞 여유가 {d + 0.15:.2f} m보다 짧음')
                    return 1
            gx, gy, gth = x0 + d * math.cos(th0), y0 + d * math.sin(th0), th0
        else:
            if len(a.values) != 3:
                ap.error(f'{a.cmd} X Y YAW_DEG')
            gx, gy, gth = a.values[0], a.values[1], math.radians(a.values[2])
            if a.cmd == 'to' and math.hypot(gx - x0, gy - y0) > 2.5:
                print('중단: 목표가 2.5 m보다 멂')
                return 1
        if a.cmd == 'plan':
            return plan_only(run, gx, gy, gth, max(1, a.repeat))
        return drive(run, gx, gy, gth, start)
    finally:
        run.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
