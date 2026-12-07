#!/usr/bin/env python3
"""Measure how the robot reacted to obstacles that appeared in front of it, from a recorded bag (PC).

Needs a bag with /scan /odom /tf_static and the velocity chain (record_slam_bag.sh NAME /cmd_vel_nav
/cmd_vel_smoothed /cmd_vel /collision_monitor_state). Front clearance per scan = nearest scan point in
the corridor ahead of the footprint (|y| <= HALF, x > FRONT in base_footprint) minus FRONT.
An event starts when the clearance drops by at least JUMP between consecutive scans to below NEAR
(something appeared; a wall coming closer while driving shrinks it smoothly) while the robot is moving.
Per event:
  t_obs        the first scan showing the obstacle
  t_zero_*     first command <= 0.005 m/s after t_obs on /cmd_vel_nav (MPPI), /cmd_vel_smoothed
               (velocity smoother), /cmd_vel (after the collision monitor) -> which stage stopped the robot
  t_stop       odom speed (pose difference) below 0.005 m/s for 0.3 s
  travel       odom distance from t_obs to t_stop; clearance at t_stop and the minimum after t_obs
  monitor      collision monitor actions seen (0 none, 1 stop, 2 slowdown, 3 approach, 4 limit)
Usage:  python3 obstacle_stop_eval.py BAG [--out fig.png] [--jump 0.10] [--near 0.60] [--front 0.100]
        [--half 0.168] [--at EPOCH ...]   (--at: analyse these times instead of detecting jumps)
        Recordings before 2026-12-03 used the old footprint: --front 0.125 --half 0.17.
"""
import argparse
import math

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message

TYPES = {'/scan': 'sensor_msgs.msg.LaserScan', '/odom': 'nav_msgs.msg.Odometry',
         '/tf_static': 'tf2_msgs.msg.TFMessage', '/cmd_vel_nav': 'geometry_msgs.msg.TwistStamped',
         '/cmd_vel_smoothed': 'geometry_msgs.msg.TwistStamped', '/cmd_vel': 'geometry_msgs.msg.TwistStamped',
         '/collision_monitor_state': 'nav2_msgs.msg.CollisionMonitorState'}


def msg_type(name):
    mod, cls = name.rsplit('.', 1)
    return getattr(__import__(mod, fromlist=[cls]), cls)


def read(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    have = {t.name for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in TYPES if t in have]))
    cls = {t: msg_type(v) for t, v in TYPES.items()}
    out = {t: [] for t in TYPES}
    while r.has_next():
        topic, data, t_rx = r.read_next()
        out[topic].append((t_rx * 1e-9, deserialize_message(data, cls[topic])))
    return out, have


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def scan_pose(tf_static):
    """base_footprint -> scan frame (x, y, yaw) from /tf_static (2D)."""
    edges = {}
    for _, m in tf_static:
        for tr in m.transforms:
            q = tr.transform.rotation
            edges[tr.child_frame_id] = (tr.header.frame_id, tr.transform.translation.x, tr.transform.translation.y,
                                        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
    return edges


def chain(edges, child, root='base_footprint'):
    x, y, a = 0.0, 0.0, 0.0
    f = child
    while f != root:
        if f not in edges:
            raise SystemExit(f'no static transform from {root} to {child} (stopped at {f})')
        parent, px, py, pa = edges[f]
        # pose of f in parent: compose parent<-f with f<-child
        x, y = px + math.cos(pa) * x - math.sin(pa) * y, py + math.sin(pa) * x + math.cos(pa) * y
        a += pa
        f = parent
    return x, y, a


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--out')
    ap.add_argument('--jump', type=float, default=0.10)
    ap.add_argument('--near', type=float, default=0.60)
    ap.add_argument('--front', type=float, default=0.100)
    ap.add_argument('--half', type=float, default=0.168)
    ap.add_argument('--at', type=float, nargs='*')
    a = ap.parse_args()
    d, have = read(a.bag)
    missing = [t for t in TYPES if t not in have]
    if missing:
        print('missing topics:', ' '.join(missing))
    edges = scan_pose(d['/tf_static'])
    frame = d['/scan'][0][1].header.frame_id
    sx, sy, sa = chain(edges, frame)
    # front clearance per scan
    ts, clear = [], []
    for _, m in d['/scan']:
        r = np.asarray(m.ranges, float)
        ang = m.angle_min + m.angle_increment * np.arange(len(r))
        ok = np.isfinite(r) & (r > m.range_min) & (r < m.range_max)
        x = sx + r * np.cos(ang + sa)
        y = sy + r * np.sin(ang + sa)
        sel = ok & (np.abs(y) <= a.half) & (x > a.front)
        ts.append(stamp(m))
        clear.append(float(x[sel].min() - a.front) if sel.any() else float('inf'))
    ts, clear = np.array(ts), np.array(clear)
    # odom speed from pose difference (header stamps)
    od = np.array([(stamp(m), m.pose.pose.position.x, m.pose.pose.position.y) for _, m in d['/odom']])
    tm = 0.5 * (od[1:, 0] + od[:-1, 0])
    ds = np.hypot(np.diff(od[:, 1]), np.diff(od[:, 2]))
    v = ds / np.maximum(np.diff(od[:, 0]), 1e-3)
    s_cum = np.r_[0, np.cumsum(ds)]

    def cmd(topic):
        return np.array([(stamp(m), m.twist.linear.x) for _, m in d[topic]]) if d[topic] else np.zeros((0, 2))
    cmds = {k: cmd(k) for k in ('/cmd_vel_nav', '/cmd_vel_smoothed', '/cmd_vel')}
    mon = [(t, m.action_type, m.polygon_name) for t, m in d['/collision_monitor_state']]

    def speed_at(t):
        i = np.searchsorted(tm, t)
        return float(v[min(max(i, 0), len(v) - 1)])

    if a.at:
        events = [int(np.searchsorted(ts, t)) for t in a.at]
    else:
        events = []
        for i in range(1, len(ts)):
            if clear[i] < a.near and clear[i - 1] - clear[i] >= a.jump and speed_at(ts[i]) > 0.02:
                if not events or ts[i] - ts[events[-1]] > 3.0:
                    events.append(i)
    print(f'scan frame {frame} at ({sx:+.3f}, {sy:+.3f}) m, yaw {math.degrees(sa):+.1f} deg in base_footprint; '
          f'corridor |y| <= {a.half} m beyond x = {a.front} m; {len(events)} event(s)')
    rows = []
    for k, i in enumerate(events):
        t0 = ts[i]
        res = dict(k=k + 1, t0=t0, c0=clear[i], v0=speed_at(t0))
        for name, c in cmds.items():
            j = np.flatnonzero((c[:, 0] >= t0) & (np.abs(c[:, 1]) <= 0.005)) if len(c) else []
            res[name] = float(c[j[0], 0] - t0) if len(j) else float('nan')
        still = v < 0.005
        t_stop = float('nan')
        for j in np.flatnonzero((tm >= t0) & still):
            win = (tm >= tm[j]) & (tm <= tm[j] + 0.3)
            if still[win].all():
                t_stop = float(tm[j])
                break
        res['t_stop'] = t_stop - t0
        if np.isfinite(t_stop):
            i0, i1 = np.searchsorted(od[:, 0], t0), np.searchsorted(od[:, 0], t_stop)
            res['travel'] = float(s_cum[min(i1, len(s_cum) - 1)] - s_cum[min(i0, len(s_cum) - 1)])
            res['c_stop'] = float(clear[min(np.searchsorted(ts, t_stop), len(ts) - 1)])
        else:
            res['travel'] = res['c_stop'] = float('nan')
        after = (ts >= t0) & (ts <= t0 + 10)
        res['c_min'] = float(clear[after].min())
        res['mon'] = sorted({(act, poly) for t, act, poly in mon if t0 - 0.5 <= t <= t0 + 10 and act != 0})
        rows.append(res)
        print(f'#{k + 1} t_obs {t0:.2f}: clearance {res["c0"] * 100:.1f} cm, speed {res["v0"]:.3f} m/s | zero after: '
              f'nav {res["/cmd_vel_nav"]:.2f} s, smoothed {res["/cmd_vel_smoothed"]:.2f} s, out {res["/cmd_vel"]:.2f} s | '
              f'stopped {res["t_stop"]:.2f} s, travel {res["travel"] * 100:.1f} cm, clearance at stop '
              f'{res["c_stop"] * 100:.1f} cm, min {res["c_min"] * 100:.1f} cm | monitor {res["mon"]}')
    if a.out and rows:
        plot(a, rows, ts, clear, tm, v, cmds, mon)


def plot(a, rows, ts, clear, tm, v, cmds, mon):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib import font_manager
    if any(f.name == 'NanumGothic' for f in font_manager.fontManager.ttflist):
        plt.rcParams['font.family'] = 'NanumGothic'
    plt.rcParams['axes.unicode_minus'] = False
    n = len(rows)
    fig, ax = plt.subplots(2, n, figsize=(5.2 * n, 6.2), sharex='col', squeeze=False)
    cols = {'/cmd_vel_nav': ('#9a9a9a', 'MPPI 명령'), '/cmd_vel_smoothed': ('#00b894', '속도 평활 뒤'),
            '/cmd_vel': ('#f47230', '충돌 감시 뒤(바퀴로)')}
    for k, r in enumerate(rows):
        t0 = r['t0']
        lo, hi = -2.0, 6.0
        a0, a1 = ax[0, k], ax[1, k]
        w = (ts >= t0 + lo) & (ts <= t0 + hi)
        a0.plot(ts[w] - t0, np.minimum(clear[w], 1.0) * 100, '.-', color='#257de0', ms=3, lw=1)
        a0.axhline(0, color='#191919', lw=1)
        a0.set_ylabel('몸 앞 여유 [cm]')
        a0.set_title(f'#{r["k"]}: 장애물 {r["c0"] * 100:.0f} cm 앞에 나타남 → 정지 {r["t_stop"]:.2f} s, '
                     f'여유 {r["c_stop"] * 100:.0f} cm', fontsize=9)
        w = (tm >= t0 + lo) & (tm <= t0 + hi)
        a1.plot(tm[w] - t0, v[w], '-', color='#257de0', lw=2, label='실제 속도(odom)')
        for name, c in cmds.items():
            if len(c):
                w = (c[:, 0] >= t0 + lo) & (c[:, 0] <= t0 + hi)
                a1.step(c[w, 0] - t0, c[w, 1], where='post', color=cols[name][0], lw=1, label=cols[name][1])
        a1.set_ylabel('속도 [m/s]')
        a1.set_xlabel('장애물이 처음 보인 뒤 시간 [s]')
        for axx in (a0, a1):
            axx.axvline(0, color='#bbbbbb', ls=':', lw=1)
            if np.isfinite(r['t_stop']):
                axx.axvline(r['t_stop'], color='#bbbbbb', ls='--', lw=1)
            axx.grid(color='#e5e5e5', lw=0.8)
        a1.legend(fontsize=7, loc='upper right', frameon=False)
    fig.tight_layout()
    fig.savefig(a.out, dpi=120, facecolor='white')
    print('plot ->', a.out)


if __name__ == '__main__':
    main()
