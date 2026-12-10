#!/usr/bin/env python3
"""How well does one /scan_filtered sit on the map walls at the current TF pose? (robot still)

  python3 scan_map_align.py --out evidence/<date>/data/s3_00_start

Writes points.csv (scan points in map, distance to the nearest occupied cell) and summary.txt.
Map cells are 5 cm, so a median near 2.5 cm is as good as it gets.
  --reloc: first search +-0.30 m / +-15 deg around the TF pose for the pose whose scan sits best on the walls,
  publish it on /initialpose (AMCL), wait 3 s, then measure. Searches only near the TF pose: the arena is
  180-deg symmetric, a wider search can lock onto the mirror pose.
"""
import argparse
import csv
import math
import os
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

ap = argparse.ArgumentParser()
ap.add_argument('--out', required=True)
ap.add_argument('--reloc', action='store_true')
ap.add_argument('--guess', default='', help='reloc: search around "x,y,yaw_deg" instead of the TF pose (TF reset or far off)')
a = ap.parse_args()

rclpy.init()
n = rclpy.create_node('scan_map_align')
tf = Buffer()
TransformListener(tf, n)
st = {}
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan_filtered', lambda m: st.__setitem__('scan', m), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 4 or 'map' not in st or 'scan' not in st:
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - t0 > 15:
        raise SystemExit('no /map or /scan_filtered')
m, s = st['map'], st['scan']
if a.reloc:
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from scipy.ndimage import distance_transform_edt
    g0 = np.array(m.data).reshape(m.info.height, m.info.width)
    res0, ox0, oy0 = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
    edt = distance_transform_edt(g0 <= 50) * res0  # m to the nearest occupied cell
    sb = tf.lookup_transform('base_footprint', s.header.frame_id, Time())
    sq = sb.transform.rotation
    syaw = math.atan2(2 * (sq.w * sq.z + sq.x * sq.y), 1 - 2 * (sq.y * sq.y + sq.z * sq.z))
    r0 = np.array(s.ranges)
    a0 = s.angle_min + np.arange(len(r0)) * s.angle_increment
    k = np.isfinite(r0) & (r0 > s.range_min) & (r0 < s.range_max)
    px = sb.transform.translation.x + r0[k] * np.cos(a0[k] + syaw)  # scan points in base_footprint
    py = sb.transform.translation.y + r0[k] * np.sin(a0[k] + syaw)
    b0 = tf.lookup_transform('map', 'base_footprint', Time())
    q0 = b0.transform.rotation
    y0 = math.atan2(2 * (q0.w * q0.z + q0.x * q0.y), 1 - 2 * (q0.y * q0.y + q0.z * q0.z))
    x0, yy0 = b0.transform.translation.x, b0.transform.translation.y
    if a.guess:
        x0, yy0, y0 = [float(v) for v in a.guess.split(',')]
        y0 = math.radians(y0)

    def score(bx, by, bth):
        mx = bx + px * math.cos(bth) - py * math.sin(bth)
        my = by + px * math.sin(bth) + py * math.cos(bth)
        i = np.clip(((my - oy0) / res0).astype(int), 0, g0.shape[0] - 1)
        j = np.clip(((mx - ox0) / res0).astype(int), 0, g0.shape[1] - 1)
        return np.minimum(edt[i, j], 0.15).mean()
    best = (score(x0, yy0, y0), x0, yy0, y0)
    for step, span, aspan in ((0.03, 0.30, math.radians(15)), (0.01, 0.04, math.radians(2))):
        cx, cy, cth = best[1:]
        for dx in np.arange(-span, span + 1e-9, step):
            for dy in np.arange(-span, span + 1e-9, step):
                for dth in np.linspace(-aspan, aspan, 31 if step > 0.02 else 21):
                    v = score(cx + dx, cy + dy, cth + dth)
                    if v < best[0]:
                        best = (v, cx + dx, cy + dy, cth + dth)
    print(f'TF pose ({x0:.3f}, {yy0:.3f}, {math.degrees(y0):.1f} deg) -> scan best ({best[1]:.3f}, {best[2]:.3f}, '
          f'{math.degrees(best[3]):.1f} deg), shift {100 * math.hypot(best[1] - x0, best[2] - yy0):.1f} cm')
    ip = PoseWithCovarianceStamped()
    ip.header.frame_id = 'map'
    ip.header.stamp = n.get_clock().now().to_msg()
    ip.pose.pose.position.x, ip.pose.pose.position.y = float(best[1]), float(best[2])
    ip.pose.pose.orientation.z, ip.pose.pose.orientation.w = math.sin(best[3] / 2), math.cos(best[3] / 2)
    ip.pose.covariance[0] = ip.pose.covariance[7] = 0.02 ** 2
    ip.pose.covariance[35] = math.radians(2) ** 2
    pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    t1 = time.time()
    while time.time() - t1 < 1.5:
        rclpy.spin_once(n, timeout_sec=0.05)
    pub.publish(ip)
    t1 = time.time()
    while time.time() - t1 < 3.0:
        rclpy.spin_once(n, timeout_sec=0.05)
    s = st['scan']
t = tf.lookup_transform('map', s.header.frame_id, Time())
q = t.transform.rotation
yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
tx, ty = t.transform.translation.x, t.transform.translation.y
r = np.array(s.ranges)
ang = s.angle_min + np.arange(len(r)) * s.angle_increment
ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
x, y = tx + r[ok] * np.cos(ang[ok] + yaw), ty + r[ok] * np.sin(ang[ok] + yaw)
g = np.array(m.data).reshape(m.info.height, m.info.width)
res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
occ = np.argwhere(g > 50)
oc = np.c_[ox + (occ[:, 1] + .5) * res, oy + (occ[:, 0] + .5) * res]
d = np.sqrt(((np.c_[x, y][:, None, :] - oc[None, :, :]) ** 2).sum(-1)).min(1)

base = tf.lookup_transform('map', 'base_footprint', Time())
bq = base.transform.rotation
byaw = math.atan2(2 * (bq.w * bq.z + bq.x * bq.y), 1 - 2 * (bq.y * bq.y + bq.z * bq.z))
os.makedirs(a.out, exist_ok=True)
with open(os.path.join(a.out, 'points.csv'), 'w') as f:
    csv.writer(f).writerows([('x', 'y', 'dist_to_wall')] + list(zip(x, y, d)))
lines = [time.strftime('%Y-%m-%d %H:%M:%S'),
         f'pose map->base_footprint ({base.transform.translation.x:.3f}, {base.transform.translation.y:.3f}, '
         f'{math.degrees(byaw):.1f} deg)',
         f'scan points {len(d)}: dist to nearest wall cell median {np.median(d) * 100:.1f} cm, '
         f'p90 {np.percentile(d, 90) * 100:.1f} cm, within 5 cm {np.mean(d < 0.05) * 100:.0f}%, '
         f'beyond 15 cm {np.mean(d > 0.15) * 100:.0f}%']
open(os.path.join(a.out, 'summary.txt'), 'w').write('\n'.join(lines) + '\n')
print('\n'.join(lines))
