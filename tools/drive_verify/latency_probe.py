#!/usr/bin/env python3
"""Record message age (PC receive time - header stamp) of the drive topics for --secs s.

  python3 latency_probe.py --secs 20 --out evidence/<date>/data/s1_latency

Writes samples.csv (wall_time, topic, stamp, age) and summary.txt (rate, mean, p95, max per topic).
Age includes the PC-Pi clock offset (chrony, about 0.5 ms here).
"""
import argparse
import csv
import os
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan
from tf2_msgs.msg import TFMessage

ap = argparse.ArgumentParser()
ap.add_argument('--secs', type=float, default=20.0)
ap.add_argument('--out', required=True)
a = ap.parse_args()

rclpy.init()
n = rclpy.create_node('latency_probe')
rows = []


def rec(topic):
    def cb(m):
        now = time.time()
        if isinstance(m, TFMessage):  # only the TF the controller reads
            for t in m.transforms:
                if t.child_frame_id == 'base_footprint':
                    s = t.header.stamp
                    rows.append((now, f'tf {t.header.frame_id}->base_footprint', s.sec + s.nanosec * 1e-9))
            return
        s = m.header.stamp
        rows.append((now, topic, s.sec + s.nanosec * 1e-9))
    return cb


for topic, typ in (('/odom', Odometry), ('/imu', Imu), ('/scan', LaserScan), ('/scan_filtered', LaserScan)):
    n.create_subscription(typ, topic, rec(topic), qos_profile_sensor_data)
n.create_subscription(TFMessage, '/tf', rec('/tf'), 100)

t0 = time.time()
while time.time() - t0 < a.secs:
    rclpy.spin_once(n, timeout_sec=0.05)

os.makedirs(a.out, exist_ok=True)
with open(os.path.join(a.out, 'samples.csv'), 'w') as f:
    w = csv.writer(f)
    w.writerow(('wall_time', 'topic', 'stamp', 'age'))
    w.writerows((wt, tp, st, wt - st) for wt, tp, st in rows)
lines = [f'{a.secs:.0f} s, {time.strftime("%Y-%m-%d %H:%M:%S")}']
for tp in sorted({r[1] for r in rows}):
    ages = sorted(wt - st for wt, t_, st in rows if t_ == tp)
    lines.append(f'{tp}: {len(ages) / a.secs:.1f} Hz  age mean {sum(ages) / len(ages) * 1e3:.1f} ms  '
                 f'p95 {ages[int(0.95 * (len(ages) - 1))] * 1e3:.1f} ms  max {ages[-1] * 1e3:.1f} ms')
open(os.path.join(a.out, 'summary.txt'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
