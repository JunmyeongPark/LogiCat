#!/usr/bin/env python3
"""Send one TrackGoal to control_master and log until it ends (drive-control-verify-prompt.md, stages 2-4).

Paths are built from the robot's current pose (TF map -> base_footprint), in the map frame, 1 cm apart.
  track_goal_cli.py spin 1.5708
  track_goal_cli.py straight 0.5          (negative = backward)
  track_goal_cli.py line 1.5 [--heading 90] [--approach 0.30] [--precise]
  track_goal_cli.py wp --via "1.2,0.8 1.6,1.2" [--smooth] [--approach 0.30] [--precise]   # map-frame waypoints
  track_goal_cli.py nav --goal "1.2,0.8,180" [--approach 0.30] [--precise]   # Nav2 path (nav_planner.launch.py)
  track_goal_cli.py astar --goal "1.80,1.00,0" [--lead 0.12] --approach 0.30 --precise   # planning A* (mission_astar/)
  track_goal_cli.py lshape 0.8 0.6 [--right]
  track_goal_cli.py scurve 1.2 0.15
  track_goal_cli.py reverse 0.3 [--precise]
  track_goal_cli.py stop
  track_goal_cli.py --selftest
Every run writes <out>/<time>_<cmd>[_<tag>]/ status.csv (all /track/status of this id, with wall time), pose.csv
(TF at 50 Hz), path.csv, cmd.csv (/cmd_vel_smoothed and /cmd_vel), odom.csv (wheel /odom), summary.txt.
Ctrl+C sends STOP.
"""
import argparse
import csv
import math
import os
import sys
import time

STEP = 0.01


def _line(x, y, yaw, length):
    n = max(1, int(round(abs(length) / STEP)))
    return [(x + math.cos(yaw) * length * i / n, y + math.sin(yaw) * length * i / n) for i in range(n + 1)]


def build_path(cmd, x, y, yaw, a):
    """(x, y) points in the map frame from the start pose."""
    if cmd == 'line':
        return _line(x, y, yaw + math.radians(a.heading), a.length)
    if cmd == 'reverse':  # straight back along the current heading
        return _line(x, y, yaw + math.pi, a.length)
    if cmd == 'lshape':
        p = _line(x, y, yaw, a.length)
        turn = -math.pi / 2 if a.right else math.pi / 2
        return p + _line(*p[-1], yaw + turn, a.second)[1:]
    if cmd == 'scurve':  # lane change: sideways by `second` over `length`, path starts and ends along the heading
        # (12-10 first version was one sine period: it starts 38 deg off the heading for 0.8 m / 0.1 m)
        n = max(2, int(round(a.length / STEP)))
        c, s = math.cos(yaw), math.sin(yaw)
        pts = []
        for i in range(n + 1):
            u = a.length * i / n
            v = a.second * (u / a.length - math.sin(2 * math.pi * u / a.length) / (2 * math.pi))
            pts.append((x + c * u - s * v, y + s * u + c * v))
        return pts
    if cmd == 'wp':  # map-frame waypoints from the current position: straight legs, or a smooth curve through them
        pts = [(x, y)] + [tuple(map(float, w.split(','))) for w in a.via.split()]
        if len(pts) < 2:
            raise ValueError('wp needs --via')
        if a.smooth and len(pts) > 2:
            ext = [pts[0]] + pts + [pts[-1]]
            dense = []
            for i in range(1, len(ext) - 2):
                p0, p1, p2, p3 = ext[i - 1], ext[i], ext[i + 1], ext[i + 2]
                for k in range(50):
                    t = k / 50
                    dense.append(tuple(0.5 * (2 * p1[j] + (p2[j] - p0[j]) * t + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t * t
                                              + (3 * p1[j] - p0[j] - 3 * p2[j] + p3[j]) * t ** 3) for j in (0, 1)))
            dense.append(pts[-1])
            pts = dense
        cum = [0.0]  # resample every STEP along the arc length
        for i in range(1, len(pts)):
            cum.append(cum[-1] + math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]))
        out, i = [], 0
        for k in range(int(cum[-1] / STEP) + 1):
            d = k * STEP
            while i < len(pts) - 2 and cum[i + 1] < d:
                i += 1
            u = (d - cum[i]) / ((cum[i + 1] - cum[i]) or 1e-12)
            out.append((pts[i][0] + u * (pts[i + 1][0] - pts[i][0]), pts[i][1] + u * (pts[i + 1][1] - pts[i][1])))
        if math.hypot(out[-1][0] - pts[-1][0], out[-1][1] - pts[-1][1]) > 1e-6:
            out.append(pts[-1])
        return out
    raise ValueError(cmd)


def lateral_error(path, px, py):
    """Distance from (px, py) to the polyline."""
    best = float('inf')
    for (x0, y0), (x1, y1) in zip(path, path[1:]):
        dx, dy = x1 - x0, y1 - y0
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / L2))
        best = min(best, math.hypot(px - (x0 + t * dx), py - (y0 + t * dy)))
    return best


def selftest():
    class A:
        heading = 0.0; length = 1.0; second = 0.5; right = False
    p = build_path('line', 0, 0, 0, A)
    assert len(p) == 101 and abs(p[-1][0] - 1) < 1e-9 and abs(p[-1][1]) < 1e-9
    p = build_path('lshape', 0, 0, 0, A)
    assert abs(p[-1][0] - 1) < 1e-9 and abs(p[-1][1] - 0.5) < 1e-9
    A.right = True
    assert abs(build_path('lshape', 0, 0, 0, A)[-1][1] + 0.5) < 1e-9
    p = build_path('reverse', 1, 1, 0, A)
    assert abs(p[-1][0]) < 1e-9 and abs(p[-1][1] - 1) < 1e-9
    A.via, A.smooth = '1,0 1,1', False
    p = build_path('wp', 0, 0, 0, A)
    assert abs(p[-1][0] - 1) < 0.011 and abs(p[-1][1] - 1) < 0.011 and 190 <= len(p) <= 205
    A.smooth = True
    p = build_path('wp', 0, 0, 0, A)
    assert abs(p[-1][0] - 1) < 0.011 and abs(p[-1][1] - 1) < 0.011 and max(math.hypot(p[i + 1][0] - p[i][0], p[i + 1][1] - p[i][1]) for i in range(len(p) - 1)) < 0.0101
    p = build_path('scurve', 0, 0, math.pi / 2, A)  # facing +y: ends 1 m ahead, 0.5 m to the left (-x)
    assert abs(p[-1][0] + 0.5) < 1e-9 and abs(p[-1][1] - 1) < 1e-9
    assert abs(p[1][0]) < 1e-4  # starts along the heading
    assert abs(lateral_error([(0, 0), (1, 0)], 0.5, 0.2) - 0.2) < 1e-9
    assert abs(lateral_error([(0, 0), (1, 0)], 2.0, 0.0) - 1.0) < 1e-9
    print('selftest ok')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', nargs='?', choices=['spin', 'straight', 'line', 'lshape', 'scurve', 'wp', 'nav', 'astar', 'reverse', 'stop'])
    ap.add_argument('length', nargs='?', type=float, default=0.0, help='m (spin: rad)')
    ap.add_argument('second', nargs='?', type=float, default=0.0, help='lshape: 2nd leg m, scurve: amplitude m')
    ap.add_argument('--via', default='', help='wp: map waypoints "x,y x,y ..." after the current position')
    ap.add_argument('--smooth', action='store_true', help='wp: Catmull-Rom curve through the waypoints')
    ap.add_argument('--goal', default='', help='nav: map goal "x,y,yaw_deg"; the path comes from Nav2 /compute_path_to_pose')
    ap.add_argument('--lead', type=float, default=0.0, help='astar: straight-in lead m (planning approach_lead 0.12 for bins/objects)')
    ap.add_argument('--heading', type=float, default=0.0, help='line: deg from the current heading')
    ap.add_argument('--right', action='store_true', help='lshape turns right')
    ap.add_argument('--approach', type=float, default=0.0, help='NORMAL approach_distance m')
    ap.add_argument('--precise', action='store_true', help='precise_end')
    ap.add_argument('--out', default=os.path.expanduser('~/workspaces/LogiCat_ws/drive-verify/evidence/' + time.strftime('%Y-%m-%d') + '/data'))
    ap.add_argument('--timeout', type=float, default=120.0, help='s, then STOP (the tool, not control)')
    ap.add_argument('--settle', type=float, default=2.0, help='s of pose logging after the end')
    ap.add_argument('--tag', default='', help='suffix for the run dir, e.g. s3_straight_1')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if not a.cmd:
        ap.error('cmd required')

    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from logicat_interfaces.msg import TrackGoal, TrackStatus
    from nav_msgs.msg import Path
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('track_goal_cli')
    tf = Buffer()
    TransformListener(tf, node)
    pub = node.create_publisher(TrackGoal, '/track/goal', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
    statuses, cmds, odoms = [], [], []
    for topic in ('/cmd_vel_smoothed', '/cmd_vel'):
        node.create_subscription(TwistStamped, topic, lambda m, t=topic: cmds.append(
            (time.time(), t, m.twist.linear.x, m.twist.angular.z)), 50)
    node.create_subscription(Odometry, '/odom', lambda m: odoms.append(
        (time.time(), m.pose.pose.position.x, m.pose.pose.position.y, m.twist.twist.linear.x, m.twist.twist.angular.z)), 50)
    node.create_subscription(TrackStatus, '/track/status', lambda m: statuses.append((time.time(), m)),
                             QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                                        durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def pose():
        t = tf.lookup_transform('map', 'base_footprint', Time())
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
        return t.transform.translation.x, t.transform.translation.y, yaw, st

    gid = int(time.time() * 10) % (2 ** 32)

    def stop_goal():
        g = TrackGoal(id=(gid + 1) % (2 ** 32), mode=TrackGoal.STOP)
        pub.publish(g)

    # wait for a subscriber and a pose
    t0 = time.time()
    start = None
    while time.time() - t0 < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            start = pose()
        except Exception:
            start = None
        if start and pub.get_subscription_count() > 0:
            break
    if pub.get_subscription_count() == 0:
        print('no subscriber on /track/goal (control_master up? same domain/RMW?)')
        return 1
    if a.cmd != 'stop' and start is None:
        print('no TF map -> base_footprint')
        return 1

    g = TrackGoal(id=gid)
    path = []
    if a.cmd == 'stop':
        g.mode = TrackGoal.STOP
    elif a.cmd == 'spin':
        g.mode, g.angle = TrackGoal.SPIN, a.length
    elif a.cmd == 'straight':
        g.mode, g.distance = TrackGoal.STRAIGHT, a.length
    else:
        x, y, yaw, _ = start
        if a.cmd == 'astar':  # planning_master's A* (mission_astar/ links logicat_mission_core), map layer only
            import subprocess
            gx, gy, gyaw = map(float, a.goal.split(','))
            exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'mission_astar', 'build', 'mission_astar_cli')
            mp = os.path.expanduser('~/workspaces/LogiCat_ws/src/maps/arena_p3.yaml')
            r = subprocess.run([exe, mp, str(x), str(y), str(math.degrees(yaw)), str(gx), str(gy), str(gyaw), str(a.lead)],
                               capture_output=True, text=True)
            print(r.stderr.strip())
            if r.returncode != 0:
                return 1
            ast = [tuple(map(float, ln.split(','))) for ln in r.stdout.split()]
            path = [(p[0], p[1]) for p in ast]
            nav_poses = []
            for px_, py_, pyaw in ast:  # as planning sends them: A* poses with their own headings
                ps = PoseStamped()
                ps.pose.position.x, ps.pose.position.y = px_, py_
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(pyaw / 2), math.cos(pyaw / 2)
                nav_poses.append(ps)
        elif a.cmd == 'nav':  # Nav2 plans from the robot TF (use_start false); its path goes to control unchanged
            from nav2_msgs.action import ComputePathToPose
            from rclpy.action import ActionClient
            gx, gy, gyaw = map(float, a.goal.split(','))
            ac = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
            if not ac.wait_for_server(timeout_sec=5.0):
                print('no /compute_path_to_pose (nav_planner.launch.py up?)')
                return 1
            req = ComputePathToPose.Goal(planner_id='GridBased', use_start=False)
            req.goal.header.frame_id = 'map'
            req.goal.pose.position.x, req.goal.pose.position.y = gx, gy
            req.goal.pose.orientation.z, req.goal.pose.orientation.w = math.sin(math.radians(gyaw) / 2), math.cos(math.radians(gyaw) / 2)
            fut = ac.send_goal_async(req)
            rclpy.spin_until_future_complete(node, fut, timeout_sec=5.0)
            res = fut.result().get_result_async()
            rclpy.spin_until_future_complete(node, res, timeout_sec=10.0)
            r = res.result().result
            if r.error_code != 0 or not r.path.poses:
                print(f'Nav2 plan failed: error {r.error_code} {r.error_msg}')
                return 1
            path = [(q.pose.position.x, q.pose.position.y) for q in r.path.poses]
            nav_poses = r.path.poses  # kept as Nav2 gave them: the start turn in place is repeated points with only yaw changing
            print(f'Nav2 path {len(path)} poses, planning {r.planning_time.sec + r.planning_time.nanosec * 1e-9:.2f} s')
        else:
            path = build_path(a.cmd, x, y, yaw, a)
        g.mode = TrackGoal.REVERSE if a.cmd == 'reverse' else TrackGoal.NORMAL
        g.approach_distance = a.approach
        g.precise_end = a.precise
        g.path = Path()
        g.path.header.frame_id = 'map'
        g.path.header.stamp = node.get_clock().now().to_msg()
        heading = yaw if a.cmd == 'reverse' else None
        for i, (px, py) in enumerate(path):
            if a.cmd in ('nav', 'astar'):
                ps = nav_poses[i]
                ps.header = g.path.header
                g.path.poses.append(ps)
                continue
            ps = PoseStamped()
            ps.header = g.path.header
            ps.pose.position.x, ps.pose.position.y = px, py
            if heading is None:  # face along the path
                j = min(i + 1, len(path) - 1)
                k = j - 1 if j > 0 else 0
                h = math.atan2(path[j][1] - path[k][1], path[j][0] - path[k][0])
            else:  # REVERSE: robot keeps facing the original heading
                h = heading
            ps.pose.orientation.z, ps.pose.orientation.w = math.sin(h / 2), math.cos(h / 2)
            g.path.poses.append(ps)

    run = os.path.join(a.out, time.strftime('%Y%m%d_%H%M%S') + '_' + a.cmd + ('_' + a.tag if a.tag else ''))
    os.makedirs(run, exist_ok=True)
    with open(os.path.join(run, 'path.csv'), 'w') as f:
        csv.writer(f).writerows([('x', 'y')] + path)
    pub.publish(g)
    print(f'sent id {gid} {a.cmd} {a.length} {a.second}  log: {run}')

    poses, end = [], None
    t_send = time.time()
    try:
        while time.time() - t_send < a.timeout:
            rclpy.spin_once(node, timeout_sec=0.02)
            try:
                p = pose()
                poses.append((time.time(), *p))
            except Exception:
                pass
            mine = [s for _, s in statuses if s.id == gid]
            if mine and mine[-1].state != TrackStatus.RUNNING:
                end = mine[-1]
                break
            if a.cmd == 'stop' and time.time() - t_send > 1.0:
                break
        else:
            print('tool timeout: sending STOP')
            stop_goal()
    except KeyboardInterrupt:
        print('Ctrl+C: sending STOP')
        stop_goal()

    if end is None:  # after a STOP: collect this goal's end state
        t1 = time.time()
        while time.time() - t1 < 1.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            mine = [s for _, s in statuses if s.id == gid]
            if mine and mine[-1].state != TrackStatus.RUNNING:
                end = mine[-1]
                break
    t_end = time.time()
    while time.time() - t_end < a.settle:  # keep logging: the robot coasts and AMCL settles after the end
        rclpy.spin_once(node, timeout_sec=0.02)
        try:
            poses.append((time.time(), *pose()))
        except Exception:
            pass
    mine = [s for _, s in statuses if s.id == gid]
    with open(os.path.join(run, 'status.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(('wall_time', 'id', 'state', 'mode', 'error_code', 'remaining', 'lateral_error', 'commanding', 'detail'))
        for wt, s in statuses:  # every goal id: a replacing or STOP goal shows up here too
            w.writerow((wt, s.id, s.state, s.mode, s.error_code, s.remaining, s.lateral_error, s.commanding, s.detail))
    with open(os.path.join(run, 'cmd.csv'), 'w') as f:
        csv.writer(f).writerows([('wall_time', 'topic', 'v', 'w')] + cmds)
    with open(os.path.join(run, 'odom.csv'), 'w') as f:
        csv.writer(f).writerows([('wall_time', 'x', 'y', 'v', 'w')] + odoms)
    with open(os.path.join(run, 'pose.csv'), 'w') as f:
        w = csv.writer(f)
        w.writerow(('wall_time', 'x', 'y', 'yaw', 'tf_stamp', 'tf_age'))
        for wt, x, y, yaw, st in poses:
            w.writerow((wt, x, y, yaw, st, wt - st))

    lines = [f'cmd {a.cmd} {a.length} {a.second} via [{a.via}] smooth {a.smooth} goal [{a.goal}] lead {a.lead} heading {a.heading} right {a.right} '
             f'approach {a.approach} precise {a.precise} id {gid}']
    names = {0: 'RUNNING', 1: 'SUCCEEDED', 2: 'FAILED', 3: 'CANCELED'}
    lines.append('end: ' + (f'{names.get(end.state)} code {end.error_code} {end.detail}' if end else 'none'))
    if start and poses:
        x0, y0, yaw0, _ = start
        _, x1, y1, yaw1, _ = poses[-1]
        dyaw = math.atan2(math.sin(yaw1 - yaw0), math.cos(yaw1 - yaw0))
        at_end = [p for p in poses if p[0] <= t_end]
        if at_end:
            _, xe, ye, yawe, _ = at_end[-1]
            de = math.atan2(math.sin(yawe - yaw0), math.cos(yawe - yaw0))
            lines.append(f'at end status: ({xe:.3f}, {ye:.3f}, {math.degrees(yawe):.1f} deg)  '
                         f'moved {math.hypot(xe - x0, ye - y0):.3f} m, turned {de:.4f} rad')
        lines.append(f'start ({x0:.3f}, {y0:.3f}, {math.degrees(yaw0):.1f} deg)  '
                     f'end ({x1:.3f}, {y1:.3f}, {math.degrees(yaw1):.1f} deg)  '
                     f'moved {math.hypot(x1 - x0, y1 - y0):.3f} m, turned {dyaw:.4f} rad (after {a.settle:.0f} s settle)')
        ages = sorted(p[0] - p[4] for p in poses)
        lines.append(f'tf age (incl. clock offset) mean {sum(ages) / len(ages) * 1e3:.0f} ms  '
                     f'p95 {ages[int(0.95 * (len(ages) - 1))] * 1e3:.0f} ms  max {ages[-1] * 1e3:.0f} ms  '
                     f'>0.5 s: {sum(a_ > 0.5 for a_ in ages)}/{len(ages)}')
        if len(path) > 1:
            errs = [lateral_error(path, p[1], p[2]) for p in poses]
            rmse = math.sqrt(sum(e * e for e in errs) / len(errs))
            ex, ey = path[-1]
            lines.append(f'lateral (TF vs path) RMSE {rmse * 100:.2f} cm  max {max(errs) * 100:.2f} cm  '
                         f'end-to-goal {math.hypot(x1 - ex, y1 - ey) * 100:.2f} cm')
    if mine:
        lines.append(f'status lateral_error max {max(abs(s.lateral_error) for s in mine) * 100:.2f} cm, '
                     f'modes seen {sorted({s.mode for s in mine})}')
    open(os.path.join(run, 'summary.txt'), 'w').write('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
