"""One /detect (detect_bins) goal -> bin tags in the robot frame via TF at the image stamp, one CSV row per tag.

Uses TF instead of the floor plane: in bin_look_pose the bin walls can win the floor RANSAC.

    python3 tag_check.py --label d40_a0 [--tape X Y] [--frames 5] [--csv results.csv]
--tape: tape-measured tag centre [m] from the robot body centre on the floor (x forward, y left); converted to
base_footprint (wheel axle centre) with BODY_X = -0.064 (base_link visual origin, turtlebot3_waffle_pi.urdf.xacro).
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
from tf2_ros import Buffer, TransformListener

BASE = "base_footprint"
TAG_Z = 0.100  # tag centre above the floor on the inner back wall (R6 assets, recycle_bin.usda)
BODY_X = -0.064  # robot body centre in base_footprint (base_link visual origin)


def quat_to_R(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--label", required=True)
    ap.add_argument("--tape", nargs=2, type=float)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--csv", default=str(Path(__file__).with_name("results.csv")))
    a = ap.parse_args()

    rclpy.init()
    node = Node("tag_check")
    buf = Buffer()
    TransformListener(buf, node)
    client = ActionClient(node, Detect, "/detect")
    if not client.wait_for_server(timeout_sec=5.0):
        raise SystemExit("/detect server not found")
    goal = Detect.Goal(detect_bins=True, frames=a.frames)
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    res_fut = fut.result().get_result_async()
    rclpy.spin_until_future_complete(node, res_fut)
    res = res_fut.result().result

    stamp = Time.from_msg(res.header.stamp)
    tf_note = "stamp"
    try:
        tf = buf.lookup_transform(BASE, res.header.frame_id, stamp, timeout=Duration(seconds=1.0))
    except Exception:  # robot does not move during the test, so the latest TF is the same pose
        tf = buf.lookup_transform(BASE, res.header.frame_id, Time(), timeout=Duration(seconds=2.0))
        tf_note = "latest"
    R = quat_to_R(tf.transform.rotation)
    t = np.array([tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z])

    tags = [d for d in res.detections if d.object_class == "bin_tag"]
    print(f"fault '{res.fault.code}'  tf {tf_note}  tags {len(tags)}")
    rows = []
    for d in tags:
        c = np.array([d.position.x, d.position.y, d.position.z])
        b = R @ c + t
        dist = math.hypot(b[0], b[1])
        bearing = math.degrees(math.atan2(b[1], b[0]))
        row = dict(time=time.strftime("%H:%M:%S"), label=a.label, stamp=f"{res.header.stamp.sec}.{res.header.stamp.nanosec:09d}",
                   tag_id=d.tag_id, partial=d.partial, cam_x=c[0], cam_y=c[1], cam_z=c[2],
                   base_x=b[0], base_y=b[1], base_z=b[2], z_err=b[2] - TAG_Z, dist=dist, bearing_deg=bearing,
                   tape_x="", tape_y="", err_x="", err_y="", err_xy="", tf=tf_note)
        if a.tape:
            tx = a.tape[0] + BODY_X
            ex, ey = b[0] - tx, b[1] - a.tape[1]
            row.update(tape_x=tx, tape_y=a.tape[1], err_x=ex, err_y=ey, err_xy=math.hypot(ex, ey))
        rows.append(row)
        print(f"  id {d.tag_id}  base x {b[0]:+.3f} y {b[1]:+.3f} z {b[2]:.3f} m (z err {100 * (b[2] - TAG_Z):+.1f} cm)"
              f"  dist {dist:.3f} m  bearing {bearing:+.1f} deg  partial {d.partial}"
              + (f"  tape err {100 * row['err_xy']:.1f} cm (x {100 * row['err_x']:+.1f}, y {100 * row['err_y']:+.1f})" if a.tape else ""))
    if not rows:
        rows.append(dict(time=time.strftime("%H:%M:%S"), label=a.label, stamp=f"{res.header.stamp.sec}.{res.header.stamp.nanosec:09d}",
                         tag_id="none", tf=tf_note))
    new = not Path(a.csv).exists()
    keys = ["time", "label", "stamp", "tag_id", "partial", "cam_x", "cam_y", "cam_z", "base_x", "base_y", "base_z",
            "z_err", "dist", "bearing_deg", "tape_x", "tape_y", "err_x", "err_y", "err_xy", "tf"]
    with open(a.csv, "a", newline="") as f:
        w = csv.DictWriter(f, keys, extrasaction="ignore")
        if new:
            w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
