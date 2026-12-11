#!/usr/bin/env python3
"""Read-only: split the LiDAR scan into clusters and print each one's length, to set the wall-vs-object thresholds.

Neighbouring returns more than --gap apart start a new cluster. Per cluster: bearing and distance of its middle in
base_link (+ = left), extent (end to end), point count and rms distance of the points from the end-to-end line
(a wall is ~0, a bottle's arc is a few mm). Points inside the body box are ignored. Sends nothing.
  python3 scan_clusters.py [--topic /scan_filtered] [--gap 0.03] [--lam 10] [--max-range 1.5] [--count 5]
  python3 scan_clusters.py --selftest
"""
import argparse
import math
import time

FRONT, REAR, HALF_WIDTH = 0.100, -0.210, 0.158  # Nav2 footprint (nav2.yaml), as scan_sectors.py


def clusters(points, gap, step=0.0, lam=0.0):
    """points: [(x, y)] in beam order, seen from the origin. Returns lists of consecutive points no more than `gap`
    apart, or with lam > 0 (rad) no more than r*sin(step)/sin(lam-step) + gap (adaptive breakpoint: a surface seen
    at a grazing angle down to lam stays one cluster; step = beam increment)."""
    k = math.sin(step) / math.sin(lam - step) if lam > step > 0 else 0.0
    out = []
    for p in points:
        if out and math.dist(out[-1][-1], p) <= gap + k * math.hypot(*out[-1][-1]):
            out[-1].append(p)
        else:
            out.append([p])
    if len(out) > 1 and math.dist(out[-1][-1], out[0][0]) <= gap:  # the scan wraps around
        out[0] = out.pop() + out[0]
    return out


def describe(c):
    (x0, y0), (x1, y1) = c[0], c[-1]
    ext = math.hypot(x1 - x0, y1 - y0)
    if ext > 1e-6:
        rms = math.sqrt(sum(((x - x0) * (y1 - y0) - (y - y0) * (x1 - x0)) ** 2 for x, y in c) / len(c)) / ext
    else:
        rms = 0.0
    mx, my = c[len(c) // 2]
    return ext, len(c), rms, math.degrees(math.atan2(my, mx)), math.hypot(mx, my)


def selftest():
    wall = [(0.5, -0.3 + 0.01 * k) for k in range(61)]  # 0.6 m straight wall
    bottle = [(0.8 - 0.0325 * math.cos(a), 0.4 + 0.0325 * math.sin(a)) for a in (-1.0, -0.5, 0.0, 0.5, 1.0)]
    cs = clusters(wall + bottle, 0.03)
    assert len(cs) == 2, cs
    ew, _, rw, _, _ = describe(cs[0])
    eb, nb, rb, _, _ = describe(cs[1])
    assert abs(ew - 0.6) < 1e-6 and rw < 1e-9, (ew, rw)
    assert 0.05 < eb < 0.06 and nb == 5 and rb > 0.003, (eb, rb)
    assert len(clusters([(1, 0), (1, 0.01), (1.2, 0), (1, -0.01)], 0.03)) == 2  # wrap-around joined
    step = math.radians(0.9)  # wall at 1 m seen at a grazing angle: fixed gap splits it, adaptive keeps it
    graze = [(1.0, math.tan(math.radians(60) + i * step)) for i in range(5)]
    assert len(clusters(graze, 0.03)) == 5 and len(clusters(graze, 0.03, step, math.radians(10))) == 1
    print('selftest ok')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--topic', default='/scan_filtered')
    ap.add_argument('--gap', type=float, default=0.03)
    ap.add_argument('--lam', type=float, default=10.0, help='adaptive breakpoint angle [deg], 0 = fixed --gap')
    ap.add_argument('--max-range', type=float, default=1.5)
    ap.add_argument('--count', type=int, default=5, help='scans to print, 1 s apart')
    ap.add_argument('--selftest', action='store_true')
    a = ap.parse_args()
    if a.selftest:
        return selftest()

    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformListener

    rclpy.init()
    node = rclpy.create_node('scan_clusters')
    tf = Buffer()
    TransformListener(tf, node)
    scans = []
    node.create_subscription(LaserScan, a.topic, scans.append, qos_profile_sensor_data)
    for n in range(a.count):
        scans.clear()
        deadline = time.monotonic() + 10.0
        while not scans and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not scans:
            print(f'ERROR: {a.topic} 수신 없음')
            return 1
        msg = scans[-1]
        t = None
        while t is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if tf.can_transform('base_link', msg.header.frame_id, rclpy.time.Time()):
                t = tf.lookup_transform('base_link', msg.header.frame_id, rclpy.time.Time()).transform
        if t is None:
            print(f'ERROR: TF base_link <- {msg.header.frame_id} 없음')
            return 1
        q = t.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        flip = 1 if 1 - 2 * (q.x * q.x + q.y * q.y) > 0 else -1  # scan frame upside down
        pts, origin = [], (t.translation.x, t.translation.y)
        for i, r in enumerate(msg.ranges):
            if not (math.isfinite(r) and msg.range_min < r < min(msg.range_max, a.max_range)):
                continue
            b = msg.angle_min + i * msg.angle_increment
            lx, ly = r * math.cos(b), flip * r * math.sin(b)
            x = t.translation.x + lx * math.cos(yaw) - ly * math.sin(yaw)
            y = t.translation.y + lx * math.sin(yaw) + ly * math.cos(yaw)
            if not (REAR - 0.01 <= x <= FRONT + 0.01 and abs(y) <= HALF_WIDTH + 0.01):
                pts.append((x, y))
        print(f'--- scan {n + 1}/{a.count}: increment {math.degrees(msg.angle_increment):.2f}°, '
              f'{len(pts)} points within {a.max_range} m, gap {a.gap} m, lam {a.lam}°')
        # clusters() measures range from its origin: hand it points relative to the LiDAR
        rel = [(x - origin[0], y - origin[1]) for x, y in pts]
        cs = clusters(rel, a.gap, abs(msg.angle_increment), math.radians(a.lam))
        cs = [[(x + origin[0], y + origin[1]) for x, y in c] for c in cs]
        rows = sorted((describe(c) for c in cs), key=lambda d: d[3])
        for ext, k, rms, bearing, dist in rows:
            print(f'  방위 {bearing:+6.1f}°  거리 {dist:.2f} m  길이 {ext * 100:5.1f} cm  점 {k:3d}  '
                  f'직선 오차 {rms * 1000:4.1f} mm')
        time.sleep(1.0)
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
