#!/usr/bin/env python3
"""Measure how far the robot turned (and moved) by matching LiDAR scans taken while it stood still
before and after a test: an angle reference that does not go through AMCL or the TF chain.

  python3 lidar_angle.py bag <bag_dir> [--secs 1.5] [--out result.txt]   # still scans at the bag's start and end
  python3 lidar_angle.py --selftest

Each 'before' scan is matched to each 'after' scan with 2-D point-to-line ICP (nearest neighbour within
0.10 m). The robot's turn = rotation that maps the after-scan onto the before-scan. The spread over the
N x N pairs shows the noise. Uses /scan_filtered (robot body removed) in the LiDAR frame; the turn angle
does not depend on where the LiDAR sits on the robot, the shift does (it is the LiDAR's shift).
"""
import argparse
import math
import sys

import numpy as np
from scipy.spatial import cKDTree


def points(ranges, a0, da, rmin=0.12, rmax=3.5):
    r = np.asarray(ranges, dtype=float)
    a = a0 + np.arange(len(r)) * da
    ok = np.isfinite(r) & (r > rmin) & (r < rmax)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])]


def normals(pts, kd, k=6):
    """Unit normal of each point from its k neighbours (walls are lines)."""
    _, j = kd.query(pts, k=k)
    nb = pts[j] - pts[j].mean(1, keepdims=True)
    cov = np.einsum('nki,nkj->nij', nb, nb)
    w, v = np.linalg.eigh(cov)
    return v[:, :, 0], w[:, 0] / np.maximum(w[:, 1], 1e-12)  # smallest-eigenvalue direction, flatness


def icp(src, dst, th0=0.0, iters=60, gate=0.10, t0=(0.0, 0.0)):
    """Point-to-line ICP -> (theta, tx, ty, rms, inlier_frac) with R(theta) @ src + t ~= dst.
    Point-to-point is biased here: scan points from two viewpoints do not land on the same wall spots."""
    kd = cKDTree(dst)
    nrm, flat = normals(dst, kd)
    th, t = th0, np.array(t0, dtype=float)
    for i in range(iters):
        c, s = math.cos(th), math.sin(th)
        cur = src @ np.array([[c, s], [-s, c]]) + t
        d, j = kd.query(cur)
        g = gate if i > 5 else 3 * gate  # wide gate first: the start guess may be a few degrees off
        m = (d < g) & (flat[j] < 0.05)
        if m.sum() < 20:
            break
        p, q, n = cur[m], dst[j[m]], nrm[j[m]]
        # small extra rotation dth about the origin and shift dt: minimise sum (n . (p + dth*perp(p) + dt - q))^2
        perp = np.c_[-p[:, 1], p[:, 0]]
        A = np.c_[np.einsum('ij,ij->i', n, perp), n]
        b = -np.einsum('ij,ij->i', n, p - q)
        x = np.linalg.lstsq(A, b, rcond=None)[0]
        dth, dt = x[0], x[1:]
        cd, sd = math.cos(dth), math.sin(dth)
        th += dth
        t = t @ np.array([[cd, sd], [-sd, cd]]) + dt
        if abs(dth) < 1e-7 and np.linalg.norm(dt) < 1e-7:
            break
    c, s = math.cos(th), math.sin(th)
    d, j = kd.query(src @ np.array([[c, s], [-s, c]]) + t)
    m = d < gate
    e = np.abs(np.einsum('ij,ij->i', nrm[j], src @ np.array([[c, s], [-s, c]]) + t - dst[j]))
    return th, t[0], t[1], float(np.sqrt(np.mean(e[m] ** 2))) if m.any() else float('nan'), float(m.mean())


def turn(before, after, init=0.0, t0=(0.0, 0.0)):
    """Robot turn from scan lists: after-scan rotated by +turn lands on the before-scan."""
    res = [icp(a, b, init, t0=t0) for b in before for a in after]
    good = [r for r in res if r[4] > 0.6]
    if not good:
        return None, res
    th = np.unwrap([r[0] for r in good])
    return dict(turn=float(np.mean(th)), turn_std=float(np.std(th)), shift_x=float(np.mean([r[1] for r in good])),
                shift_y=float(np.mean([r[2] for r in good])), rms=float(np.mean([r[3] for r in good])),
                inlier=float(np.mean([r[4] for r in good])), pairs=len(good), of=len(res)), res


def from_bag(path, secs):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    rd = rosbag2_py.SequentialReader()
    rd.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    rd.set_filter(rosbag2_py.StorageFilter(topics=['/scan_filtered']))
    scans = []
    while rd.has_next():
        _, data, t = rd.read_next()  # receive time is fine for picking the still ends
        m = deserialize_message(data, LaserScan)
        scans.append((t * 1e-9, points(m.ranges, m.angle_min, m.angle_increment)))
    if len(scans) < 4:
        sys.exit('too few /scan_filtered messages in the bag')
    t0, t1 = scans[0][0], scans[-1][0]
    return [p for t, p in scans if t <= t0 + secs], [p for t, p in scans if t >= t1 - secs]


def selftest():
    rng = np.random.default_rng(1)
    # a 2.25 x 1.9 m room with the LiDAR at (0.6, 0.6), plus a box
    walls = [((0, 0), (2.25, 0)), ((2.25, 0), (2.25, 1.9)), ((2.25, 1.9), (0, 1.9)), ((0, 1.9), (0, 0)),
             ((1.5, 0), (1.5, 0.4)), ((0.75, 1.9), (0.75, 1.5))]

    def scan(x, y, yaw):
        a = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        r = np.full(a.shape, np.inf)
        for (x1, y1), (x2, y2) in walls:
            dx, dy = x2 - x1, y2 - y1
            for k, ang in enumerate(a):
                ux, uy = math.cos(ang + yaw), math.sin(ang + yaw)
                den = ux * dy - uy * dx
                if abs(den) < 1e-9:
                    continue
                tt = ((x1 - x) * dy - (y1 - y) * dx) / den
                u = ((x1 - x) * uy - (y1 - y) * ux) / den
                if tt > 0 and 0 <= u <= 1:
                    r[k] = min(r[k], tt)
        return points(r + rng.normal(0, 0.005, r.shape), -math.pi, 2 * math.pi / 360)

    for true_turn in (math.pi / 2, -math.pi / 2, math.pi):
        b = [scan(0.6, 0.6, 0.0) for _ in range(3)]
        a = [scan(0.61, 0.59, true_turn) for _ in range(3)]
        r, _ = turn(b, a, init=true_turn + math.radians(3))
        err = math.atan2(math.sin(r['turn'] - true_turn), math.cos(r['turn'] - true_turn))
        assert abs(err) < math.radians(0.3), (true_turn, r)
    print('selftest ok')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', nargs='?', choices=['bag'])
    ap.add_argument('path', nargs='?')
    ap.add_argument('--secs', type=float, default=1.5, help='still time used at each end of the bag')
    ap.add_argument('--init', type=float, default=None, help='start guess of the turn, deg (default: search)')
    ap.add_argument('--init-shift', type=float, nargs=2, default=None, metavar=('X', 'Y'),
                    help='start guess of the LiDAR move in the before-frame, m (needed for long moves)')
    ap.add_argument('--out')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()
    if a.mode != 'bag' or not a.path:
        ap.error('bag <bag_dir> required')
    before, after = from_bag(a.path, a.secs)
    if a.init is None:  # coarse search over the start guess with the first pair, keep the best fit
        t0 = a.init_shift or (0.0, 0.0)
        best = max((icp(after[0], before[0], math.radians(g), t0=t0) for g in range(-180, 180, 15)), key=lambda r: (r[4], -r[3]))
        init = best[0]
    else:
        init = math.radians(a.init)
    r, _ = turn(before, after, init, t0=a.init_shift or (0.0, 0.0))
    if r is None:
        sys.exit('ICP did not converge (inlier < 60 %)')
    lines = [f'lidar scan match: {len(before)} before x {len(after)} after scans ({r["pairs"]}/{r["of"]} pairs ok)',
             f'turn {r["turn"]:.4f} rad ({math.degrees(r["turn"]):.2f} deg), std {math.degrees(r["turn_std"]):.2f} deg',
             f'lidar shift ({r["shift_x"] * 100:.1f}, {r["shift_y"] * 100:.1f}) cm in the before-frame '
             f'(length {math.hypot(r["shift_x"], r["shift_y"]) * 100:.1f} cm), '
             f'fit rms {r["rms"] * 100:.2f} cm, inliers {r["inlier"] * 100:.0f} %']
    print('\n'.join(lines))
    if a.out:
        open(a.out, 'w').write('\n'.join(lines) + '\n')


if __name__ == '__main__':
    sys.exit(main())
