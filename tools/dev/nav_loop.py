#!/usr/bin/env python3
"""Drive laps of a closed waypoint loop with Nav2, one NavigateToPose goal per waypoint (Pi, Nav2 running).

For the obstacle-detour test: the robot keeps lapping the maze while someone puts a box on the route, and
the log shows whether each leg still arrives (replanned around the box) or fails.
Waypoints are map-frame x,y pairs in driving order; each goal's heading is the direction it is approached
from (previous waypoint -> this one), and the robot turns on the spot at the start of the next leg. Pointing it
at the next waypoint instead stalled the robot: MPPI's GoalAngleCritic takes over within 0.5 m of the goal
(PathAlign and PreferForward switch off there), so the robot turned to the goal heading early and could not
close the remaining 0.36 m sideways (real robot and Isaac, 2026-12-02). A goal that ends with error 102
(transform; map -> odom arriving late over Wi-Fi) is sent once more before it counts as a failure.
Each goal asks for --bt (default navigate_to_pose_no_backup_replan.xml: the no-BackUp tree without the "reuse
the old path while it is valid" branch). With the default tree a new goal could follow the previous goal's path,
which ends where the robot already is, and succeed at once 0.7 m short (2026-12-02 19:45-19:47). As a second guard, a
success that leaves the robot more than the xy tolerance + 0.15 m from the goal is sent once more.
NavigateToPose rather than NavigateThroughPoses, whose default tree backs up blind.
Goal headings come from the planner: before each goal the script asks compute_path_to_pose for the path and points
the goal along its last 0.25 m (falls back to the straight-line direction). Among boxes the path often arrives
from another side than the straight line, and a goal heading 90 deg off the arrival direction stalls the robot
0.3 m short (GoalAngleCritic, 2026-12-02 20:4x, return to the start in the five-box maze).
Goals are stamped 0 ("latest transform"; see nav_step.py). A goal that runs past --timeout is cancelled.
Stops after --max-fail failed legs in a row, when the battery median drops below --min-v, or on Ctrl+C
(cancels the active goal). Prints one line per leg with epoch times for matching with recorded bags, and
writes the map pose at 10 Hz to --csv (epoch, lap, leg, x, y, yaw) for plotting the detours.
--first N starts the laps at waypoint N (1-based) instead of the nearest one.
--home X,Y[,YAW_DEG] (or --home start = the pose when the script starts) drives there before lap 1 and after
the last lap: first to the point with the heading it arrives with, then, if a heading is given, a second goal on
the same point that turns the robot on the spot to that heading. The controller's xy and yaw goal tolerances are
set to --home-tol (0.10 m) and --home-yaw-tol (0.10 rad) for these goals and restored afterwards.
--laps 0 only does the home goals.
Usage on the Pi:
  python3 nav_loop.py --laps 3 --csv ~/loop.csv  X1,Y1 X2,Y2 X3,Y3 X4,Y4 [--timeout 60] [--max-fail 2]
                      [--first N] [--home X,Y[,YAW_DEG] | --home start] [--home-tol 0.10] [--home-yaw-tol 0.10]
"""
import argparse
import csv
import math
import os
import statistics
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.action import ActionClient
from sensor_msgs.msg import BatteryState
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('waypoints', nargs='+', help='map-frame X,Y in driving order (at least 3)')
    ap.add_argument('--laps', type=int, default=3)
    ap.add_argument('--timeout', type=float, default=60.0, help='s per leg')
    ap.add_argument('--max-fail', type=int, default=2, help='stop after this many failed legs in a row')
    ap.add_argument('--min-v', type=float, default=11.0, help='stop below this battery voltage (10 s median)')
    ap.add_argument('--csv', default=None)
    ap.add_argument('--first', type=int, default=0, help='1-based index of the first waypoint (default: nearest)')
    ap.add_argument('--home', default=None, help="X,Y[,YAW_DEG] or 'start': before lap 1 and after the last lap")
    ap.add_argument('--home-tol', type=float, default=0.10, help='xy goal tolerance for the home goals [m]')
    ap.add_argument('--home-yaw-tol', type=float, default=0.10, help='yaw goal tolerance for the home turn [rad]')
    ap.add_argument('--bt', default=None, help='behavior tree XML for every goal (default: the always-replan tree)')
    a = ap.parse_args()
    if a.bt is None:
        try:
            from ament_index_python.packages import get_package_share_directory
            cand = os.path.join(get_package_share_directory('turtlebot3_manipulation_bringup'),
                                'config/behavior_trees/navigate_to_pose_no_backup_replan.xml')
            a.bt = cand if os.path.exists(cand) else ''
        except Exception:  # noqa: BLE001
            a.bt = ''
    home = None
    if a.home and a.home != 'start':
        home = tuple(float(v) for v in a.home.split(','))
        home = (home[0], home[1], math.radians(home[2]) if len(home) > 2 else None)
    wps = [tuple(float(v) for v in w.split(',')) for w in a.waypoints]
    if len(wps) < 3 or any(len(w) != 2 for w in wps):
        ap.error('give at least 3 waypoints as X,Y')
    if a.laps < 0 or (a.laps == 0 and not a.home):
        ap.error('--laps must be >= 1, or 0 together with --home')
    for i, (x, y) in enumerate(wps):
        nx, ny = wps[(i + 1) % len(wps)]
        if math.hypot(nx - x, ny - y) > 2.5:
            ap.error(f'waypoints {i + 1} -> {(i + 1) % len(wps) + 1} are more than 2.5 m apart')

    rclpy.init()
    node = rclpy.create_node('nav_loop')
    tf = Buffer()
    TransformListener(tf, node)
    volts = []
    node.create_subscription(BatteryState, '/battery_state',
                             lambda m: volts.append((time.monotonic(), m.voltage)), 10)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    planner = ActionClient(node, ComputePathToPose, 'compute_path_to_pose')
    out = csv.writer(open(a.csv, 'w', newline='')) if a.csv else None
    if out:
        out.writerow(['epoch', 'lap', 'leg', 'x', 'y', 'yaw'])

    def pose():
        t = tf.lookup_transform('map', 'base_link', rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def battery():
        now = time.monotonic()
        recent = [v for t, v in volts if now - t < 10.0]
        return statistics.median(recent) if recent else math.nan

    deadline = time.monotonic() + 10.0
    start = None
    while time.monotonic() < deadline and start is None:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            start = pose()
        except Exception:  # noqa: BLE001
            pass
    if start is None:
        print('ERROR: map -> base_link TF 없음 (Cartographer?)')
        return 1
    if not client.wait_for_server(timeout_sec=10.0):
        print('ERROR: navigate_to_pose 액션 서버 없음 (Nav2?)')
        return 1
    # Begin at the nearest waypoint, or at the one after it when the robot is already within 0.6 m of it: a
    # first goal closer than GoalAngleCritic's 0.5 m makes the robot turn to the goal heading on the spot and
    # stall when the goal is off to its side (lap 1, 2026-12-02 19:37).
    near = min(range(len(wps)), key=lambda i: math.hypot(wps[i][0] - start[0], wps[i][1] - start[1]))
    first = (near + 1) % len(wps) if math.hypot(wps[near][0] - start[0], wps[near][1] - start[1]) < 0.6 else near
    if a.first:
        first = (a.first - 1) % len(wps)
    if a.home == 'start':
        home = start
    print(f'시작 ({start[0]:+.2f}, {start[1]:+.2f}, {math.degrees(start[2]):+.0f}°), 경유점 {len(wps)}개, '
          f'{a.laps}바퀴, 첫 목표 {first + 1}번, 구간 제한 {a.timeout:.0f} s, 배터리 {battery():.2f} V, '
          f'행동 트리 {os.path.basename(a.bt) if a.bt else "기본"}', flush=True)

    st = {'path': 0.0, 'last': None, 'handle': None}

    def arrival_heading(gx, gy, fallback):
        """Direction of the planned path over its last 0.25 m, or fallback when no path comes back."""
        if not planner.wait_for_server(timeout_sec=2.0):
            return fallback, '직선'
        g = ComputePathToPose.Goal()
        g.goal.header.frame_id = 'map'
        g.goal.pose.position.x, g.goal.pose.position.y = gx, gy
        g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(fallback / 2), math.cos(fallback / 2)
        g.use_start = False
        fut = planner.send_goal_async(g)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        h = fut.result()
        if h is None or not h.accepted:
            return fallback, '직선'
        res = h.get_result_async()
        rclpy.spin_until_future_complete(node, res, timeout_sec=5.0)
        if not res.done() or not res.result().result.path.poses:
            return fallback, '직선'
        poses = [(q.pose.position.x, q.pose.position.y) for q in res.result().result.path.poses]
        ex, ey = poses[-1]
        for px, py in reversed(poses[:-1]):
            if math.hypot(ex - px, ey - py) >= 0.25:
                return math.atan2(ey - py, ex - px), '경로'
        return fallback, '직선'

    def drive(goal, lap, i):
        """Send one goal and wait. Returns (succeeded, error_code, text)."""
        fb = {'rec': 0}
        goal.behavior_tree = a.bt
        send = client.send_goal_async(goal, feedback_callback=lambda f: fb.__setitem__(
            'rec', max(fb['rec'], f.feedback.number_of_recoveries)))
        rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
        handle = st['handle'] = send.result()
        e0 = time.time()
        if handle is None or not handle.accepted:
            return False, -1, '목표 거절됨'
        res = handle.get_result_async()
        t0, next_log, reason = time.monotonic(), 0.0, None
        while not res.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now >= next_log:
                next_log = now + 0.1
                try:
                    x, y, th = pose()
                    if st['last']:
                        st['path'] += math.hypot(x - st['last'][0], y - st['last'][1])
                    st['last'] = (x, y)
                    if out:
                        out.writerow([f'{time.time():.2f}', lap, i + 1, f'{x:.3f}', f'{y:.3f}', f'{th:.3f}'])
                except Exception:  # noqa: BLE001
                    pass
            if now - t0 > a.timeout:
                reason = 'timeout'
                break
        if reason:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
            rclpy.spin_until_future_complete(node, res, timeout_sec=5.0)
        status = res.result().status if res.done() else -1
        code = res.result().result.error_code if res.done() else -1
        err = f' error {code}: {res.result().result.error_msg}' if res.done() and code else ''
        name = {GoalStatus.STATUS_SUCCEEDED: '성공', GoalStatus.STATUS_ABORTED: '실패',
                GoalStatus.STATUS_CANCELED: '취소'}.get(status, '알 수 없음')
        try:
            x, y, _ = pose()
            left = f'목표까지 {math.hypot(goal.pose.pose.position.x - x, goal.pose.pose.position.y - y):.2f} m'
        except Exception:  # noqa: BLE001
            left = ''
        text = (f'{name}{err}{" (" + reason + ")" if reason else ""}, {time.monotonic() - t0:.1f} s, '
                f'복구 {fb["rec"]}번, {left}, epoch {e0:.2f}~{time.time():.2f}')
        return status == GoalStatus.STATUS_SUCCEEDED, code, text

    XY_TOL, YAW_TOL = 'general_goal_checker.xy_goal_tolerance', 'general_goal_checker.yaw_goal_tolerance'

    def tolerance(tol_name, value=None):
        """Read (value None) or set a controller goal-checker parameter; returns the value read or True."""
        if value is None:
            cli = node.create_client(GetParameters, '/controller_server/get_parameters')
            req = GetParameters.Request(names=[tol_name])
        else:
            cli = node.create_client(SetParameters, '/controller_server/set_parameters')
            req = SetParameters.Request(parameters=[Parameter(name=tol_name, value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=float(value)))])
        if not cli.wait_for_service(timeout_sec=5.0):
            return None
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
        r = fut.result()
        if r is None:
            return None
        return r.values[0].double_value if value is None else all(x.successful for x in r.results)

    def home_goal(yaw):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x, goal.pose.pose.position.y = home[0], home[1]
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return goal

    def go_home(label, from_xy):
        """Drive to the home point (arrival heading), then turn on the spot to the home heading if one is set."""
        old = {n: tolerance(n) for n in (XY_TOL, YAW_TOL)}
        if None in old.values() or not tolerance(XY_TOL, a.home_tol) or not tolerance(YAW_TOL, a.home_yaw_tol):
            print(f'  {label}: 도착 허용값을 바꾸지 못함, 지금 값으로 감', flush=True)
        try:
            hth, src = arrival_heading(home[0], home[1], math.atan2(home[1] - from_xy[1], home[0] - from_xy[0]))
            steps = [(f'위치(방향 {src})', hth)] + ([('방향 맞추기', home[2])] if home[2] is not None else [])
            ok = True
            for name, yaw in steps:
                for attempt in range(3):
                    good, code, text = drive(home_goal(yaw), 0, -1)
                    try:
                        x, y, th = pose()
                    except Exception:  # noqa: BLE001
                        x = y = th = math.nan
                    dxy = math.hypot(x - home[0], y - home[1])
                    dth = abs((th - yaw + math.pi) % (2 * math.pi) - math.pi)
                    if math.isnan(dxy):
                        dxy = dth = math.inf
                    far = dxy > a.home_tol + 0.15 or (name == '방향 맞추기' and dth > a.home_yaw_tol + 0.15)
                    print(f'  {label} {name} ({home[0]:+.2f}, {home[1]:+.2f}, {math.degrees(yaw):+.0f}°): {text}; '
                          f'끝 ({x:+.3f}, {y:+.3f}, {math.degrees(th):+.1f}°), 위치 차 {dxy:.3f} m, '
                          f'방향 차 {math.degrees(dth):.1f}°', flush=True)
                    if (good and not far) or not (code == 102 or (good and far)):
                        break
                ok = ok and good and not far
            if home[2] is not None:
                print(f'  {label} 결과: 시작 자세와 위치 차 {dxy * 100:.1f} cm, 방향 차 {math.degrees(dth):.1f}°', flush=True)
            return ok
        finally:
            for n, v in old.items():
                if v is not None:
                    tolerance(n, v)

    xy_tol = tolerance(XY_TOL) or 0.25
    fails_in_row, results, stop = 0, [], None
    t_all = time.monotonic()
    try:
        if home and a.laps > 0:
            cur = pose()
            if math.hypot(cur[0] - home[0], cur[1] - home[1]) > a.home_tol and not go_home('시작점으로', cur[:2]):
                stop = '시작점에 가지 못함'
        for lap in range(1, a.laps + 1):
            if stop:
                break
            t_lap, st['path'], st['last'] = time.monotonic(), 0.0, None
            for k in range(len(wps)):
                i = (first + k) % len(wps)
                v = battery()
                if v < a.min_v:
                    stop = f'배터리 {v:.2f} V < {a.min_v} V'
                    break
                gx, gy = wps[i]
                px, py = wps[i - 1]
                gth, src = arrival_heading(gx, gy, math.atan2(gy - py, gx - px))
                goal = NavigateToPose.Goal()
                goal.pose.header.frame_id = 'map'  # stamp 0
                goal.pose.pose.position.x, goal.pose.pose.position.y = gx, gy
                goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(gth / 2), math.cos(gth / 2)
                ok, code, text = drive(goal, lap, i)
                print(f'  {lap}바퀴 {i + 1}번 ({gx:+.2f}, {gy:+.2f}, {math.degrees(gth):+.0f}° {src}): {text}', flush=True)
                if not ok and code == 102:
                    ok, code, text = drive(goal, lap, i)
                    print(f'    다시 보냄(error 102): {text}', flush=True)
                try:
                    x, y, _ = pose()
                    short = ok and math.hypot(gx - x, gy - y) > xy_tol + 0.15
                except Exception:  # noqa: BLE001
                    short = False
                if short:
                    ok, code, text = drive(goal, lap, i)
                    print(f'    다시 보냄(성공인데 목표에서 멂): {text}', flush=True)
                results.append(ok)
                fails_in_row = 0 if ok else fails_in_row + 1
                if fails_in_row >= a.max_fail:
                    stop = f'연속 실패 {fails_in_row}번'
                    break
            if stop:
                break
            print(f'{lap}바퀴 끝: {time.monotonic() - t_lap:.1f} s, 지도상 경로 {st["path"]:.2f} m, '
                  f'배터리 {battery():.2f} V', flush=True)
        if home and not stop:
            if a.laps > 0:
                last = wps[(first - 1) % len(wps)]
            else:
                cur = pose()
                last = cur[:2] if math.hypot(cur[0] - home[0], cur[1] - home[1]) > 0.05 else \
                    (home[0] - math.cos(cur[2]), home[1] - math.sin(cur[2]))  # already there: keep the heading
            if not go_home('시작점으로 돌아옴', last):
                results.append(False)
                stop = '시작점 복귀 실패'
            else:
                results.append(True)
    except KeyboardInterrupt:
        stop = 'Ctrl+C'
        try:
            cancel = st['handle'].cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        except Exception:  # noqa: BLE001
            pass
    print(f'끝: {stop or "완료"}. 구간 {len(results)}개 중 성공 {sum(results)}개, {time.monotonic() - t_all:.0f} s',
          flush=True)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if not stop and all(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
