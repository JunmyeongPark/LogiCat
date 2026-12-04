#!/usr/bin/env python3
"""Read-only watcher for a real-robot Auto SLAM run (Pi). Prints one line every INTERVAL seconds.

Per line: elapsed time, explore/status, odom pose and odometry path length, nearest LiDAR point outside the
body, battery voltage, Nav2 goal events, collision monitor actions, controller rate misses and TF errors
since START (from the Nav2 and explore launch logs), CPU and temperature. Sends nothing to the robot.
Exits early on exploration_complete, when the explore process is gone, when odometry has not moved
5 cm for STALL seconds, or when the battery voltage (median of the last 10 s) falls below --low-v.
The caller decides whether to stop the robot (real_estop.sh).

Usage on the Pi:
  python3 real_explore_watch.py START_EPOCH DURATION_S [INTERVAL_S] [STALL_S]
      [--nav2-log PATH] [--explore-log PATH] [--warn-v 11.2] [--low-v 11.0]
The logs are the Nav2 and explore launch outputs redirected to files (default ~/nav2_YYYYMMDD.log and
~/explore_YYYYMMDD.log for today). /battery_state comes from battery_state_broadcaster (robot.launch.py,
hardware mode). The voltage thresholds are provisional: no discharge curve of this battery has been
recorded yet (11.1 V nominal 3S LiPo; it ran about 65 min on 2026-12-01).
"""
import argparse
import collections
import math
import os
import re
import statistics
import subprocess
import time

import rclpy
from explore_lite_msgs.msg import ExploreStatus
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan

FRONT, REAR, HALF_WIDTH, SCAN_X = 0.100, -0.210, 0.158, -0.024  # Nav2 footprint (nav2.yaml)
BATTERY_WINDOW_S = 10.0
STAMP = re.compile(r'\[(17\d{8}\.\d+)\]')
EVENTS = {
    'goal': r'Begin navigating',
    # explore replaced a goal still in progress. Nav2 (Lyrical) logs "NavigatorMutex: Major error!" for
    # every such same-navigator preemption; it is harmless and only counts goal switches.
    'repl': r'NavigatorMutex.*requested',
    'ok': r'Goal succeeded',
    'fail': r'Goal failed|Aborting handle',
    'cm_stop': r'Robot to (approach|stop|slowdown)',
    'miss': r'Control loop missed',
    'tf_err': r'getTransform',
    'recov': r'\[(spin|wait|backup|drive_on_heading)\]|Running (Spin|Wait|BackUp)',
}


def count_events(start, paths):
    out = {k: 0 for k in EVENTS}
    last_fail = ''
    for path in paths:
        try:
            with open(path, errors='replace') as f:
                for line in f:
                    m = STAMP.search(line)
                    if not m or float(m.group(1)) < start:
                        continue
                    for k, pat in EVENTS.items():
                        if re.search(pat, line):
                            out[k] += 1
                            if k == 'fail' and 'bt_navigator' in line:
                                last_fail = re.sub(r'\x1b\[[0-9;]*m', '', line).strip()[-90:]
        except FileNotFoundError:
            pass
    return out, last_fail


def explore_log_tail(start, path):
    keep = []
    try:
        with open(path, errors='replace') as f:
            for line in f:
                m = STAMP.search(line)
                if m and float(m.group(1)) >= start and re.search(r'frontier|Exploration|REJECTED|stopping|Couldn', line):
                    keep.append(re.sub(r'\x1b\[[0-9;]*m', '', line).strip()[-110:])
    except FileNotFoundError:
        pass
    return keep


def cpu_sample():
    with open('/proc/stat') as f:
        v = [int(x) for x in f.readline().split()[1:]]
    return sum(v), v[3] + v[4]


def parse_args():
    today = time.strftime('%Y%m%d')
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('start', type=float, help='epoch seconds; log events before it are ignored')
    ap.add_argument('duration', type=float, help='seconds to watch')
    ap.add_argument('interval', type=float, nargs='?', default=30.0, help='seconds between lines (30)')
    ap.add_argument('stall', type=float, nargs='?', default=90.0, help='exit after this long without 5 cm of odometry (90)')
    ap.add_argument('--nav2-log', default=os.path.expanduser(f'~/nav2_{today}.log'))
    ap.add_argument('--explore-log', default=os.path.expanduser(f'~/explore_{today}.log'))
    ap.add_argument('--warn-v', type=float, default=11.2, help='print a warning below this voltage (11.2)')
    ap.add_argument('--low-v', type=float, default=11.0, help='exit below this voltage (11.0)')
    return ap.parse_args()


def main():
    args = parse_args()
    start, duration, interval, stall_s = args.start, args.duration, args.interval, args.stall
    for name, path in (('nav2', args.nav2_log), ('explore', args.explore_log)):
        if not os.path.exists(path):
            print(f'note: {name} log {path} not found yet; its event counts stay 0 until it exists', flush=True)
    rclpy.init()
    node = rclpy.create_node('real_explore_watch')
    st = {'status': '-', 'pose': None, 'path': 0.0, 'last': None, 'near': math.inf}
    moved_at = {'t': time.monotonic(), 'p': None}
    volts = collections.deque()  # (monotonic time, voltage)

    def on_odom(m):
        p = m.pose.pose.position
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if st['last'] is not None:
            st['path'] += math.hypot(p.x - st['last'][0], p.y - st['last'][1])
        st['last'] = (p.x, p.y)
        st['pose'] = (p.x, p.y, math.degrees(yaw))
        if moved_at['p'] is None or math.hypot(p.x - moved_at['p'][0], p.y - moved_at['p'][1]) > 0.05:
            moved_at['p'] = (p.x, p.y)
            moved_at['t'] = time.monotonic()

    def on_scan(m):
        near = math.inf
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min < r < m.range_max:
                a = m.angle_min + i * m.angle_increment
                x, y = SCAN_X + r * math.cos(a), r * math.sin(a)
                if not (REAR - 0.01 <= x <= FRONT + 0.01 and abs(y) <= HALF_WIDTH + 0.01):
                    near = min(near, math.hypot(x, y))
        st['near'] = near

    def on_battery(m):
        if math.isfinite(m.voltage) and m.voltage > 0.0:
            now = time.monotonic()
            volts.append((now, m.voltage))
            while volts and now - volts[0][0] > BATTERY_WINDOW_S:
                volts.popleft()

    def battery_volts():
        # Median over the window: the voltage sags while the wheels and arm draw current.
        if not volts or time.monotonic() - volts[-1][0] > 3.0:
            return math.nan
        return statistics.median(v for _, v in volts)

    node.create_subscription(Odometry, '/odom', on_odom, 20)
    node.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
    node.create_subscription(BatteryState, '/battery_state', on_battery, qos_profile_sensor_data)
    node.create_subscription(ExploreStatus, '/explore/status', lambda m: st.__setitem__('status', m.status),
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    t0 = time.monotonic()
    next_print = t0 + min(interval, 5.0)
    cpu0 = cpu_sample()
    seen_tail = 0
    reason = 'chunk done'
    while time.monotonic() - t0 < duration:
        rclpy.spin_once(node, timeout_sec=0.1)
        now = time.monotonic()
        if now < next_print:
            continue
        next_print = now + interval
        cpu1 = cpu_sample()
        busy = 1 - (cpu1[1] - cpu0[1]) / max(cpu1[0] - cpu0[0], 1)
        cpu0 = cpu1
        temp = int(open('/sys/class/thermal/thermal_zone0/temp').read()) / 1000
        ev, last_fail = count_events(start, (args.nav2_log, args.explore_log))
        alive = subprocess.run(['pgrep', '-f', '[l]ib/explore_lite/explore'], capture_output=True).returncode == 0
        p = st['pose'] or (math.nan, math.nan, math.nan)
        bat = battery_volts()
        print(f'{time.time() - start:5.0f}s | {st["status"]:<22} | odom ({p[0]:+.2f},{p[1]:+.2f},{p[2]:+4.0f}°) '
              f'path {st["path"]:.2f} m | near {st["near"]:.2f} m | bat {bat:5.2f} V | goals {ev["goal"]} '
              f'repl {ev["repl"]} ok {ev["ok"]} fail {ev["fail"]} recov {ev["recov"]} | cm {ev["cm_stop"]} miss {ev["miss"]} '
              f'tf {ev["tf_err"]} | cpu {busy:.0%} {temp:.0f}°C' + ('' if alive else ' | explore NOT running'),
              flush=True)
        tail = explore_log_tail(start, args.explore_log)
        for line in tail[seen_tail:]:
            print(f'      explore: {line}', flush=True)
        seen_tail = len(tail)
        if last_fail:
            print(f'      last fail: {last_fail}', flush=True)
        if math.isnan(bat):
            print('      battery: no /battery_state in the last 3 s', flush=True)
        elif bat < args.warn_v:
            print(f'      BATTERY LOW: {bat:.2f} V < {args.warn_v:.2f} V; plan to stop and save the map', flush=True)
        if st['status'] == ExploreStatus.EXPLORATION_COMPLETE:
            reason = 'exploration_complete'
            break
        if not alive:
            reason = 'explore process gone'
            break
        if now - moved_at['t'] > stall_s:
            reason = f'no 5 cm of odometry progress for {stall_s:.0f} s'
            break
        if bat < args.low_v:
            reason = f'battery {bat:.2f} V below {args.low_v:.2f} V (median of {BATTERY_WINDOW_S:.0f} s)'
            break
    print(f'WATCH END: {reason}; odom path {st["path"]:.2f} m', flush=True)
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
