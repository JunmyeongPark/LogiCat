#!/usr/bin/env python3
"""Show the cuMotion collision spheres on the live arm in RViz (MarkerArray /cumotion_spheres, frame base_footprint).

Default shows the wrist area only: link4 blue, wrist_bracket orange, camera_link red, link5 and gripper grey.
--all adds every link. Prints how deep the link4 spheres overlap the bracket/camera spheres (the pair the planner
model now ignores). In RViz: Add -> By topic -> /cumotion_spheres.

    python3 tools/show_spheres.py                  # follows /joint_states
    python3 tools/show_spheres.py --q 0 -1 0.7 0.3 # fixed configuration
"""
import argparse
import sys
from pathlib import Path

import numpy as np
import rclpy
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "isaac_ros" / "cumotion_check"))
from cumotion_check import CollisionChecker  # noqa: E402

COLORS = {"link4": (0.1, 0.4, 1.0), "wrist_bracket": (1.0, 0.55, 0.0), "camera_link": (1.0, 0.1, 0.1)}
WRIST = {"link4", "wrist_bracket", "camera_link", "link5", "gripper_left_link", "gripper_right_link"}


def overlap(frames, xyz, r, a, b):
    """Deepest penetration (m, > 0 = overlapping) between spheres of frame a and frame b."""
    ia = [i for i, f in enumerate(frames) if f == a]
    ib = [i for i, f in enumerate(frames) if f == b]
    d = np.linalg.norm(xyz[ia][:, None] - xyz[ib][None], axis=2)
    return float((r[ia][:, None] + r[ib][None] - d).max())


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--q", type=float, nargs=4, help="joint1..4 (rad) instead of /joint_states")
    ap.add_argument("--all", action="store_true", help="show every link, not only the wrist")
    a = ap.parse_args()
    cc = CollisionChecker()
    rclpy.init()
    node = rclpy.create_node("logicat_show_spheres")
    pub = node.create_publisher(MarkerArray, "/cumotion_spheres", 1)
    q = {"q": np.array(a.q) if a.q else None}

    def on_js(m):
        pos = dict(zip(m.name, m.position))
        q["q"] = np.array([pos[f"joint{i}"] for i in range(1, 5)])

    if not a.q:
        node.create_subscription(JointState, "/joint_states", on_js, 10)
    last = {"t": 0.0}

    def tick():
        if q["q"] is None:
            return
        frames, xyz, r = cc.spheres(q["q"])
        out = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, (f, p, rad) in enumerate(zip(frames, xyz, r)):
            if not a.all and f not in WRIST:
                continue
            m = Marker(id=i, ns=f, type=Marker.SPHERE, action=Marker.ADD)
            m.header.frame_id = "base_footprint"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, p)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2 * float(rad)
            m.color.r, m.color.g, m.color.b = COLORS.get(f, (0.6, 0.6, 0.6))
            m.color.a = 0.45 if f in COLORS else 0.15
            out.markers.append(m)
        pub.publish(out)
        now = node.get_clock().now().nanoseconds * 1e-9
        if now - last["t"] > 2.0:
            last["t"] = now
            print(f"q {np.round(q['q'], 3).tolist()}  overlap link4-wrist_bracket "
                  f"{overlap(frames, xyz, r, 'link4', 'wrist_bracket') * 1000:+.0f} mm, link4-camera_link "
                  f"{overlap(frames, xyz, r, 'link4', 'camera_link') * 1000:+.0f} mm", flush=True)

    node.create_timer(0.2, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
