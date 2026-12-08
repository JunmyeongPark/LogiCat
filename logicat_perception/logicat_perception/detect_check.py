"""Send one /detect goal and print the result in tape-measure terms (real-robot check, README steps 3-5).

  camera height  = floor_plane d (lens -> floor, perpendicular)
  per detection  = floor point under the lens -> object/tag centre: forward / left [cm] on the floor,
                   straight floor distance, height above the floor, straight-line distance from the lens.
Forward = camera forward projected on the floor (same as classify.floor_axes / mission floor_to_map); with
joint1 = 0 that is the robot's forward.

    ros2 run logicat_perception detect_check [--bins] [--frames N]
"""
import math
import sys

import numpy as np
import rclpy
from logicat_interfaces.action import Detect
from rclpy.action import ActionClient
from rclpy.node import Node

POSTURE = {0: "-", 1: "standing", 2: "lying"}


def floor_axes(n):
    proj = lambda v: np.asarray(v, float) - n * (n @ np.asarray(v, float))  # noqa: E731
    f = proj([0.0, 0.0, 1.0]) + proj([0.0, -1.0, 0.0])
    f /= np.linalg.norm(f)
    return f, np.cross(n, f)


def main():
    rclpy.init()
    try:
        return run()
    finally:
        rclpy.try_shutdown()


def run():
    bins = "--bins" in sys.argv
    frames = int(sys.argv[sys.argv.index("--frames") + 1]) if "--frames" in sys.argv else 5
    node = Node("detect_check")
    ac = ActionClient(node, Detect, "detect")
    if not ac.wait_for_server(timeout_sec=10.0):
        print("/detect 서버 없음 (10 s)")
        return 1
    goal = Detect.Goal(detect_bins=bins, frames=frames)
    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print("goal 거절 또는 응답 없음")
        return 1
    rf = gh.get_result_async()
    rclpy.spin_until_future_complete(node, rf, timeout_sec=30.0)
    if rf.result() is None:
        print("결과 없음 (30 s)")
        return 1
    r = rf.result().result
    print(f"frame {r.header.frame_id or '-'}  fault '{r.fault.code}' {r.fault.detail}  floor_valid {r.floor_valid}")
    if not r.floor_valid:
        return 0
    a, b, c, d = r.floor_plane
    n = np.array([a, b, c], float)
    tilt = math.degrees(math.asin(min(1.0, abs(n @ np.array([0.0, 0.0, 1.0])))))  # optical axis below horizontal
    roll = math.degrees(math.atan2(n[0], -n[1]))
    print(f"카메라 높이(렌즈→바닥 수직) {d * 100:.1f} cm   광축 아래로 {tilt:.1f}°   좌우 기울기 {roll:+.1f}°")
    fwd, left = floor_axes(n)
    foot = -d * n
    print(f"검출 {len(r.detections)}개 (앞/왼쪽 = 렌즈 바로 아래 바닥 점 기준)")
    for i, t in enumerate(r.detections):
        p = np.array([t.position.x, t.position.y, t.position.z])
        hgt = n @ p + d
        pf = p - hgt * n - foot
        fx, ly = pf @ fwd, pf @ left
        name = t.object_class + (f" {t.tag_id}" if t.object_class == "bin_tag" else "")
        print(f"  [{i}] {name:10s} {POSTURE.get(t.posture, t.posture):8s} 앞 {fx * 100:6.1f} cm  왼쪽 {ly * 100:6.1f} cm  "
              f"바닥거리 {math.hypot(fx, ly) * 100:6.1f} cm  바닥 위 {hgt * 100:5.1f} cm  렌즈→중심 {np.linalg.norm(p) * 100:6.1f} cm  "
              f"yaw {math.degrees(t.yaw):+6.1f}°  h {t.height * 100:.1f} cm  conf {t.confidence:.2f}  partial {t.partial}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
