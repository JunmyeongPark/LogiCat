"""One stop: /detect (bins) -> tags in base_footprint and odom (TF at the image), and the wall behind the bins from
the lidar as the truth for the tag plane. Appends one row per tag to stops.csv.

Truth: bins stand with their back against the arena wall; the tag is on the inner back wall, so the tag plane is
the wall line minus WALL_OFFSET. The lidar sees the wall above the bins. Tag height truth is TAG_Z.

    python3 stop_measure.py --label s01 [--shots 3]
"""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from logicat_interfaces.action import Detect
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

import cv2
from logicat_perception.tags import make_detector

TAG_Z = 0.100
N_SCANS = 30          # lidar ranges jitter scan to scan: per-beam median over this many scans
WALL_OFFSET = 0.005   # bin back wall (3 mm) + gap to the arena wall, approximate
HERE = Path(__file__).resolve().parent


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_mat(buf, target, source):
    t = buf.lookup_transform(target, source, Time(), timeout=Duration(seconds=2.0)).transform
    return quat_to_R(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z])


def fit_wall(pts, near, half=0.30, tol=0.02, iters=200, rng=np.random.default_rng(0)):
    """RANSAC line through lidar points within `half` m of `near` (xy). Returns unit normal n (toward robot) and
    offset c with n.p + c = 0, plus inlier count."""
    P = pts[np.linalg.norm(pts - near, axis=1) < half]
    if len(P) < 8:
        return None
    best = None
    for _ in range(iters):
        a, b = P[rng.choice(len(P), 2, replace=False)]
        d = b - a
        if np.linalg.norm(d) < 0.05:
            continue
        n = np.array([-d[1], d[0]]) / np.linalg.norm(d)
        inl = np.abs((P - a) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    Q = P[best]
    c0 = Q.mean(0)
    n = np.linalg.svd(Q - c0)[2][1]
    c = -n @ c0
    if c < 0:  # robot (origin) on the positive side
        n, c = -n, -c
    return n, c, int(best.sum())


def depth_plane(save, tag_id, det, tol=0.01):
    """Bin back-wall plane from the saved median depth: pixels in a ring around the tag (outside its black square,
    within 2.5 tag widths), RANSAC + SVD. Camera optical frame, unit normal toward the camera."""
    color = cv2.imread(str(save / "color.jpg"))
    depth = cv2.imread(str(save / "depth.png"), cv2.IMREAD_UNCHANGED)
    K = np.loadtxt(save / "K.txt").ravel()
    if color is None or depth is None:
        return None
    corners, ids, _ = det(cv2.cvtColor(color, cv2.COLOR_BGR2GRAY))
    if ids is None or tag_id not in ids.ravel():
        return None
    c = corners[list(ids.ravel()).index(tag_id)].reshape(4, 2)
    ctr, side = c.mean(0), np.linalg.norm(c[0] - c[1])
    h, w = depth.shape
    v, u = np.mgrid[0:h, 0:w]
    r = np.maximum(np.abs(u - ctr[0]), np.abs(v - ctr[1]))
    m = (r > 0.75 * side) & (r < 2.5 * side) & (depth > 0)
    if m.sum() < 200:
        return None
    z = depth[m] / 1000.0
    P = np.c_[(u[m] - K[2]) * z / K[0], (v[m] - K[5]) * z / K[4], z]
    rng = np.random.default_rng(0)
    best = None
    for _ in range(200):
        s3 = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s3[1] - s3[0], s3[2] - s3[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((P - s3[0]) @ n) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    Q = P[best]
    c0 = Q.mean(0)
    n = np.linalg.svd(Q - c0)[2][2]
    cc = -n @ c0
    if cc < 0:
        n, cc = -n, -cc
    return n, cc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True)
    ap.add_argument("--shots", type=int, default=3)
    ap.add_argument("--csv", default=str(HERE / "stops.csv"))
    a = ap.parse_args()

    rclpy.init()
    node = Node("stop_measure")
    buf = Buffer()
    TransformListener(buf, node)
    scans = []
    node.create_subscription(LaserScan, "/scan", lambda m: scans.append(m), rclpy.qos.qos_profile_sensor_data)
    client = ActionClient(node, Detect, "/detect")
    if not client.wait_for_server(timeout_sec=5.0):
        raise SystemExit("/detect server not found")
    while len(scans) < N_SCANS + 2:
        rclpy.spin_once(node, timeout_sec=0.1)

    s = scans[-1]
    ang = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
    stack = np.array([m.ranges for m in scans[-N_SCANS:] if len(m.ranges) == len(s.ranges)], float)
    stack[~np.isfinite(stack) | (stack <= 0.18)] = np.nan
    with np.errstate(all="ignore"):
        R = np.nanmedian(stack, axis=0)
        jitter = np.nanstd(stack, axis=0)
        valid_frac = np.isfinite(stack).mean(0)
    ok = np.isfinite(R) & (valid_frac > 0.6)
    Rs, ts = tf_mat(buf, "base_footprint", s.header.frame_id)
    pts = (np.c_[R * np.cos(ang), R * np.sin(ang), np.zeros_like(R)][ok] @ Rs.T + ts)[:, :2]
    Ro, to = tf_mat(buf, "odom", "base_footprint")

    keys = ["time", "label", "shot", "tag_id", "partial", "base_x", "base_y", "base_z", "odom_x", "odom_y",
            "range", "bearing_deg", "view_deg", "wall_dist", "wall_inliers", "plane_err", "lidar_jitter_mm",
            "depth_plane_err", "depth_wall_vs_lidar", "z_err", "save"]
    det = make_detector()
    save_root = Path.home() / "apriltag_verify" / "2026-12-09"
    new = not Path(a.csv).exists()
    f = open(a.csv, "a", newline="")
    w = csv.DictWriter(f, keys)
    if new:
        w.writeheader()
    for shot in range(a.shots):
        fut = client.send_goal_async(Detect.Goal(detect_bins=True, frames=5))
        rclpy.spin_until_future_complete(node, fut)
        rf = fut.result().get_result_async()
        rclpy.spin_until_future_complete(node, rf)
        res = rf.result().result
        saves = sorted(p for p in save_root.iterdir() if p.is_dir())
        save = saves[-1] if saves else None
        Rc, tc = tf_mat(buf, "base_footprint", res.header.frame_id)
        tags = [d for d in res.detections if d.object_class == "bin_tag"]
        if not tags:
            print(f"  shot {shot}: no tag")
            w.writerow(dict(time=time.strftime("%H:%M:%S"), label=a.label, shot=shot, tag_id="none"))
        for d in tags:
            b = Rc @ np.array([d.position.x, d.position.y, d.position.z]) + tc
            o = Ro @ b + to
            wall = fit_wall(pts, b[:2])
            dp = depth_plane(save, d.tag_id, det) if save else None
            row = dict(time=time.strftime("%H:%M:%S"), label=a.label, shot=shot, tag_id=d.tag_id, partial=d.partial,
                       base_x=b[0], base_y=b[1], base_z=b[2], odom_x=o[0], odom_y=o[1],
                       range=math.hypot(b[0], b[1]), bearing_deg=math.degrees(math.atan2(b[1], b[0])),
                       z_err=b[2] - TAG_Z, save=save.name if save else "")
            near = np.linalg.norm(pts - b[:2], axis=1) < 0.3
            row["lidar_jitter_mm"] = 1000 * float(np.nanmedian(jitter[ok][near])) if near.any() else ""
            msg = (f"  shot {shot}: id {d.tag_id} base ({b[0]:+.3f}, {b[1]:+.3f}, {b[2]:.3f}) range {row['range']:.3f} "
                   f"bearing {row['bearing_deg']:+.1f} z_err {100 * row['z_err']:+.1f} cm")
            if wall:
                n, c, k = wall
                # signed distance of the tag from the tag plane (wall - offset); + = tag measured in front of it
                row.update(wall_dist=c, wall_inliers=k, plane_err=(n @ b[:2] + c) - WALL_OFFSET,
                           view_deg=math.degrees(math.atan2(abs(n @ np.array([-b[1], b[0]]) / max(1e-9, np.linalg.norm(b[:2]))),
                                                            abs(n @ b[:2]) / max(1e-9, np.linalg.norm(b[:2])))))
                msg += f" | wall {c:.3f} m ({k} pts) plane err {100 * row['plane_err']:+.1f} cm view {row['view_deg']:.0f} deg"
            else:
                msg += " | wall not found"
            if dp is not None:
                nc, cc = dp  # bin back-wall plane around the tag, camera frame (n.p + c = 0)
                pc = np.array([d.position.x, d.position.y, d.position.z])
                row["depth_plane_err"] = float(nc @ pc + cc)
                msg += f" | depth wall plane err {100 * row['depth_plane_err']:+.1f} cm"
                if wall:
                    # same back-wall plane in base_footprint, distance from the lidar wall along the lidar normal at the tag
                    nb = Rc @ nc
                    pb = Rc @ (-cc * nc) + tc
                    t = (pb - b) @ nb / (nb @ nb)
                    foot = b + t * nb  # point of the depth plane nearest the tag
                    row["depth_wall_vs_lidar"] = float(n @ foot[:2] + c)
                    msg += f", depth plane vs lidar wall {100 * row['depth_wall_vs_lidar']:+.1f} cm"
            print(msg)
            w.writerow({k2: (f"{v:.4f}" if isinstance(v, float) else v) for k2, v in row.items()})
    f.close()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
