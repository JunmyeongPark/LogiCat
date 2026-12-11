#!/usr/bin/env python3
"""Find where the robot stands by fitting the LiDAR scan to the map, and give that pose to AMCL (/initialpose).

The start pose in robot.env (START_X / START_Y / START_YAW) is fixed; when the robot is put down somewhere else
AMCL starts wrong. This tool scores /scan_filtered against /map (share of scan points within 5 cm of a wall):
  1. near AMCL's current pose: refine x, y, yaw to the best fit,
  2. if that fits badly (< --min-fit): search the whole map (free cells on a 5 cm lattice x 5 deg headings),
     refine the best ones and list the candidates.
It publishes /initialpose only when the fit is good and one candidate clearly wins. A nearly symmetric room can
give two poses that fit about equally: then it lists them and publishes nothing (exit code 2); run it again with
--pick=N for the one where the robot really stands (check in RViz), or --near=X,Y[,R] to search only there.
The robot does not move. The LiDAR pose in base_footprint comes from TF (URDF), so no robot-specific numbers.

Needs the localization running (map_server, AMCL, scan_self_filter):
  ./run.sh start-pose                  # fit and publish
  ./run.sh start-pose --pick=1         # take candidate 1 of the list
  ./run.sh start-pose --near=0.5,0.5   # search only within 0.6 m of (0.5, 0.5)
  ./run.sh start-pose --dry-run        # report only
Exit code: 0 pose published (or --dry-run done), 1 no fit / no data, 2 two candidates fit about equally.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

NEAR_WALL = 0.05      # m: a scan point this close to a wall counts as fitting
LATTICE = 0.05        # m: whole-map search spacing
HEADING_STEP = 5.0    # deg: whole-map search headings
MAX_POINTS = 240      # scan points used per scan (evenly subsampled)


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def distance_field(occupied, res):
    """Distance [m] from each cell to the nearest occupied cell (scipy if present, else capped at 0.2 m)."""
    try:
        from scipy import ndimage
        return ndimage.distance_transform_edt(~occupied) * res
    except ImportError:
        cap = max(1, int(round(0.20 / res)))
        dist = np.full(occupied.shape, cap * res, float)
        dist[occupied] = 0.0
        h, w = occupied.shape
        for r in range(1, cap + 1):   # every offset at chebyshev ring r, true euclidean length
            for dy in range(-r, r + 1):
                for dx in (-r, r) if abs(dy) != r else range(-r, r + 1):
                    d = math.hypot(dx, dy) * res
                    if d >= cap * res:
                        continue
                    shifted = np.zeros_like(occupied)
                    ys, yd = (slice(max(0, dy), h + min(0, dy)), slice(max(0, -dy), h + min(0, -dy)))
                    xs, xd = (slice(max(0, dx), w + min(0, dx)), slice(max(0, -dx), w + min(0, -dx)))
                    shifted[yd, xd] = occupied[ys, xs]
                    np.minimum(dist, np.where(shifted, d, np.inf), out=dist)
        return dist


class Fit(Node):
    def __init__(self, scan_topic):
        super().__init__('start_pose_fit')
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=QoSReliabilityPolicy.RELIABLE)
        self.grid = None
        self.scans = []
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'grid', m), latched)
        self.create_subscription(LaserScan, scan_topic, self.scans.append, qos_profile_sensor_data)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)

    def spin_for(self, sec):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def lookup(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, Time())
        except Exception:   # noqa: BLE001  (not available yet)
            return None
        tr = t.transform
        return tr.translation.x, tr.translation.y, quat_yaw(tr.rotation), \
            t.header.stamp.sec + t.header.stamp.nanosec * 1e-9


class Scorer:
    def __init__(self, grid, scans, lidar):
        info = grid.info
        self.ox, self.oy = info.origin.position.x, info.origin.position.y
        d = np.array(grid.data, np.int16).reshape(info.height, info.width)
        self.free = d == 0
        self.res = info.resolution
        up = max(1, int(round(self.res / 0.01)))   # distances on a 1 cm grid
        occupied = np.kron((d > 50).astype(np.uint8), np.ones((up, up), np.uint8)).astype(bool)
        self.fine = self.res / up
        # distance to the wall surface: from free space to the nearest wall cell, and from inside a wall to the
        # nearest free cell (a scan point deep inside a thick wall or an unmapped block does not fit)
        self.dist = np.where(occupied, distance_field(~occupied, self.fine), distance_field(occupied, self.fine))
        self.fh, self.fw = self.dist.shape
        lx, ly, lyaw = lidar
        pts = []
        for sc in scans:
            r = np.asarray(sc.ranges, float)
            a = sc.angle_min + np.arange(r.size) * sc.angle_increment
            k = np.isfinite(r) & (r > max(sc.range_min, 0.05)) & (r < sc.range_max)
            r, a = r[k], a[k] + lyaw
            if r.size > MAX_POINTS:
                idx = np.linspace(0, r.size - 1, MAX_POINTS).astype(int)
                r, a = r[idx], a[idx]
            pts.append(np.stack([lx + r * np.cos(a), ly + r * np.sin(a)], 1))   # in base_footprint
        self.pts = pts

    def distances(self, x, y, yaw, scans=None):
        """yaw may be an array: one row of distances per heading."""
        yaw = np.atleast_1d(yaw)[:, None]
        out = []
        for p in (self.pts if scans is None else self.pts[-scans:]):
            c, s = np.cos(yaw), np.sin(yaw)
            px = x + c * p[:, 0] - s * p[:, 1]
            py = y + s * p[:, 0] + c * p[:, 1]
            ci = ((px - self.ox) / self.fine).astype(int)
            ri = ((py - self.oy) / self.fine).astype(int)
            inside = (ci >= 0) & (ci < self.fw) & (ri >= 0) & (ri < self.fh)
            dd = np.ones(px.shape)
            dd[inside] = self.dist[ri[inside], ci[inside]]
            out.append(dd)
        return np.concatenate(out, 1)

    def fit(self, x, y, yaw):
        dd = self.distances(x, y, yaw)[0]
        return float((dd < NEAR_WALL).mean()), float(np.median(dd))

    def soft(self, x, y, yaw):
        # 1 on the wall, 0 from NEAR_WALL on: peaks at the exact pose (the plain fit is flat within 5 cm)
        return float(np.clip(1.0 - self.distances(x, y, yaw)[0] / NEAR_WALL, 0.0, 1.0).mean())

    def refine(self, x, y, yaw, steps=((0.04, 3.0), (0.02, 1.0), (0.01, 0.5), (0.005, 0.25)), rounds=8):
        for step, ast in steps:
            ast = math.radians(ast)
            for _ in range(rounds):
                best = (self.soft(x, y, yaw), x, y, yaw)
                for dx in (-step, 0.0, step):
                    for dy in (-step, 0.0, step):
                        for da in (-ast, 0.0, ast):
                            s = self.soft(x + dx, y + dy, yaw + da)
                            if s > best[0]:
                                best = (s, x + dx, y + dy, yaw + da)
                if best[1:] == (x, y, yaw):
                    break
                _, x, y, yaw = best
        return x, y, yaw

    def search(self, near=None):
        rows, cols = np.nonzero(self.free)
        fx, fy = self.ox + (cols + 0.5) * self.res, self.oy + (rows + 0.5) * self.res
        if near is not None:
            keep = np.hypot(fx - near[0], fy - near[1]) <= near[2]
            fx, fy = fx[keep], fy[keep]
        cells = {}
        for x, y in zip(fx, fy):   # one cell per lattice square
            cells.setdefault((round(x / LATTICE), round(y / LATTICE)), (x, y))
        heads = np.radians(np.arange(-180.0, 180.0, HEADING_STEP))
        coarse = []
        for x, y in cells.values():
            s = (self.distances(x, y, heads, scans=1) < NEAR_WALL).mean(1)
            i = int(np.argmax(s))
            coarse.append((float(s[i]), x, y, float(heads[i])))
        coarse.sort(reverse=True)
        cands = []
        for _, x, y, a in coarse[:15]:
            x, y, a = self.refine(x, y, a, rounds=5)
            f = self.fit(x, y, a)
            if all(math.hypot(x - c[2], y - c[3]) > 0.15 or abs(math.remainder(a - c[4], 2 * math.pi)) > 0.3
                   for c in cands):
                cands.append((f[0], f[1], x, y, a))
        cands.sort(reverse=True)
        return cands


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--scan', default='/scan_filtered')
    ap.add_argument('--base', default='base_footprint')
    ap.add_argument('--min-fit', type=float, default=0.85, help='publish only at or above this fit (0-1)')
    ap.add_argument('--pick', type=int, help='take candidate N of the whole-map list')
    ap.add_argument('--near', help='X,Y[,R]: search only within R m (default 0.6) of X, Y')
    ap.add_argument('--dry-run', action='store_true', help='report only, publish nothing')
    ap.add_argument('--wait', type=float, default=20.0, help='s to wait for /map, the scan and TF')
    args = ap.parse_args()
    near = None
    if args.near:
        v = [float(s) for s in args.near.split(',')]
        near = (v[0], v[1], v[2] if len(v) > 2 else 0.6)

    rclpy.init()
    n = Fit(args.scan)
    end = time.monotonic() + args.wait
    lidar = None
    while time.monotonic() < end:
        n.spin_for(0.2)
        if n.scans and lidar is None:
            lidar = n.lookup(args.base, n.scans[-1].header.frame_id)
        if n.grid is not None and len(n.scans) >= 5 and lidar is not None:
            break
    if n.grid is None or len(n.scans) < 5 or lidar is None:
        missing = [w for w, ok in (('/map', n.grid is not None), (args.scan, len(n.scans) >= 5),
                                   (f'TF {args.base} -> scan frame', lidar is not None)) if not ok]
        print('not ready: no ' + ', '.join(missing) + ' (is the localization running?)')
        return 1
    sc = Scorer(n.grid, n.scans[-5:], lidar[:3])

    amcl = None
    end = time.monotonic() + 3.0   # map -> odom comes with AMCL's next update (4 Hz, or only on motion)
    while amcl is None and time.monotonic() < end:
        n.spin_for(0.2)
        amcl = n.lookup('map', args.base)
    if amcl is not None and near is not None and math.hypot(amcl[0] - near[0], amcl[1] - near[1]) > near[2]:
        print('AMCL pose (%.2f, %.2f) is not near (%.2f, %.2f): ignored' % (amcl[0], amcl[1], near[0], near[1]))
        amcl = None
    best, f = None, (0.0, math.inf)
    if amcl is not None:
        f0 = sc.fit(*amcl[:3])
        best = sc.refine(*amcl[:3])
        f = sc.fit(*best)
        print('AMCL    x %.3f y %.3f yaw %6.1f : fit %3.0f %%' % (amcl[0], amcl[1], math.degrees(amcl[2]), f0[0] * 100))
        print('scanfit x %.3f y %.3f yaw %6.1f : fit %3.0f %%, median %.1f cm' % (
            best[0], best[1], math.degrees(best[2]), f[0] * 100, f[1] * 100))
    else:
        print('AMCL has no pose yet')
    ambiguous = False
    if f[0] < args.min_fit:
        print('searching the whole map%s ...' % (' within %.2f m of (%.2f, %.2f)' % (near[2], near[0], near[1])
                                                  if near else ''))
        cands = sc.search(near)
        for j, c in enumerate(cands[:4]):
            print('  [%d] x %.3f y %.3f yaw %6.1f : fit %3.0f %%, median %.1f cm' % (
                j, c[2], c[3], math.degrees(c[4]), c[0] * 100, c[1] * 100))
        if not cands:
            print('no candidate')
            return 1
        if args.pick is not None:
            if not 0 <= args.pick < min(4, len(cands)):
                print('--pick=%d is not in the list' % args.pick)
                return 1
            c = cands[args.pick]
        elif len(cands) > 1 and cands[0][0] - cands[1][0] < 0.05:
            print('two poses fit about equally (symmetric room): run again with --pick=N for the one where the '
                  'robot really stands (check in RViz), or --near=X,Y')
            ambiguous = True
            c = cands[0]
        else:
            c = cands[0]
        f, best = (c[0], c[1]), (c[2], c[3], c[4])
    if ambiguous:
        return 2
    if f[0] < args.min_fit:
        print('best fit %.0f %% is below %.0f %%: nothing published. Set the pose in RViz (2D Pose Estimate) or '
              'give --near=X,Y' % (f[0] * 100, args.min_fit * 100))
        return 1
    if args.dry_run:
        print('dry run: would publish x %.3f y %.3f yaw %.1f' % (best[0], best[1], math.degrees(best[2])))
        return 0

    p = PoseWithCovarianceStamped()
    p.header.frame_id = 'map'
    p.header.stamp = n.get_clock().now().to_msg()
    odom = n.lookup('odom', args.base)   # newest odom time: a 'now' stamp can be rejected as in the future
    if odom is not None:
        p.header.stamp.sec, p.header.stamp.nanosec = int(odom[3]), int((odom[3] % 1) * 1e9)
    p.pose.pose.position.x, p.pose.pose.position.y = float(best[0]), float(best[1])
    p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(best[2] / 2), math.cos(best[2] / 2)
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.02 ** 2
    cov[35] = math.radians(2.0) ** 2
    p.pose.covariance = cov
    for _ in range(3):
        n.pub.publish(p)
        n.spin_for(0.2)
    n.spin_for(2.0)
    now = n.lookup('map', args.base)
    print('published /initialpose x %.3f y %.3f yaw %.1f; ' % (best[0], best[1], math.degrees(best[2])) +
          ('AMCL now x %.3f y %.3f yaw %.1f' % (now[0], now[1], math.degrees(now[2])) if now
           else 'AMCL has not answered yet, check RViz'))
    n.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
