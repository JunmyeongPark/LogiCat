"""Drive the base toward a fixed bin tag and run tag_check.py at each stop; truth = start tape + odometry.

Start: robot faces the bin, arm in bin_look_pose, /detect running. Give the tag centre measured from the robot
body centre at the start (--tape X Y). The robot only moves forward toward the tag and turns in place, slowly,
and stops when the front lidar sector sees anything closer than --stop-dist.

    python3 drive_capture.py --tape 1.20 0.0 --dists 1.0 0.8 0.6 0.45 --bearings 5 12 20 [--shots 3] [--dry-run]
dists: tag distance from the body centre at each stop [m]; bearings: tag direction left of the robot heading [deg].
"""
import argparse
import math
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

BODY_X = -0.064          # body centre in base_footprint (x forward from the wheel axle)
V, W = 0.05, 0.25        # m/s, rad/s
MAX_TRAVEL = 1.2         # m from the start, hard limit
HERE = Path(__file__).resolve().parent


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Driver(Node):
    def __init__(self, stop_dist):
        super().__init__("drive_capture")
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, rclpy.qos.qos_profile_sensor_data)
        self.pose = None
        self.front_min = self.all_min = float("inf")
        self.scan = None
        self.stop_dist = stop_dist

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_scan(self, s):
        best, allm = float("inf"), float("inf")
        for i, r in enumerate(s.ranges):
            if not s.range_min < r < float("inf"):
                continue
            a = wrap(s.angle_min + i * s.angle_increment)
            if r > 0.18:  # closer returns are the robot itself (rear and right supports)
                allm = min(allm, r)
            if abs(a) < math.radians(30):
                best = min(best, r)
        self.front_min, self.all_min = best, allm
        self.scan = s

    def cmd(self, v=0.0, w=0.0):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = "base_footprint"
        m.twist.linear.x, m.twist.angular.z = v, w
        self.pub.publish(m)

    def stop(self):
        for _ in range(5):
            self.cmd()
            time.sleep(0.02)

    def spin_for(self, t):
        end = time.time() + t
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def turn_to(self, yaw, tol=math.radians(1.0)):
        while True:
            rclpy.spin_once(self, timeout_sec=0.02)
            e = wrap(yaw - self.pose[2])
            if abs(e) < tol:
                break
            self.cmd(0.0, max(-W, min(W, 1.5 * e)) if abs(e) > math.radians(5) else math.copysign(0.08, e))
        self.stop()

    def forward(self, dist, start, sign=1.0):
        x0, y0, _ = self.pose
        while True:
            rclpy.spin_once(self, timeout_sec=0.02)
            done = math.hypot(self.pose[0] - x0, self.pose[1] - y0)
            if done >= dist - 0.003:
                break
            if self.front_min < self.stop_dist:
                self.stop()
                raise RuntimeError(f"lidar: obstacle {self.front_min:.2f} m in front, stopped")
            if math.hypot(self.pose[0] - start[0], self.pose[1] - start[1]) > MAX_TRAVEL:
                self.stop()
                raise RuntimeError("travel limit reached, stopped")
            self.cmd(sign * min(V, max(0.015, 1.0 * (dist - done))), 0.0)
        self.stop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tape", nargs=2, type=float, required=True)
    ap.add_argument("--dists", nargs="+", type=float, required=True)
    ap.add_argument("--bearings", nargs="+", type=float, required=True)
    ap.add_argument("--shots", type=int, default=3)
    ap.add_argument("--stop-dist", type=float, default=0.20)
    ap.add_argument("--prefix", default="drive")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()

    rclpy.init()
    n = Driver(a.stop_dist)
    signal.signal(signal.SIGINT, lambda *_: (n.stop(), sys.exit(1)))
    while n.pose is None:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.spin_for(0.5)
    sx, sy, syaw = n.pose
    # tag in odom from the start tape (body-centre frame -> base_footprint -> odom)
    bx, by = a.tape[0] + BODY_X, a.tape[1]
    tx = sx + bx * math.cos(syaw) - by * math.sin(syaw)
    ty = sy + bx * math.sin(syaw) + by * math.cos(syaw)
    print(f"start odom ({sx:.3f}, {sy:.3f}, {math.degrees(syaw):.1f}), tag odom ({tx:.3f}, {ty:.3f})")

    try:
        for d in sorted(a.dists, reverse=True):
            # drive straight at the tag until the body centre is d from it
            p = n.pose
            bcx, bcy = p[0] + BODY_X * math.cos(p[2]), p[1] + BODY_X * math.sin(p[2])
            to_tag = math.atan2(ty - bcy, tx - bcx)
            cur = math.hypot(tx - bcx, ty - bcy)
            if cur - d > 0.005:
                print(f"-> drive {cur - d:.3f} m to tag distance {d:.2f}")
                if not a.dry_run:
                    n.turn_to(to_tag)
                    n.forward(cur - d, (sx, sy))
            for b in a.bearings:
                p = n.pose
                bcx, bcy = p[0] + BODY_X * math.cos(p[2]), p[1] + BODY_X * math.sin(p[2])
                yaw = wrap(math.atan2(ty - bcy, tx - bcx) - math.radians(b))
                if not a.dry_run:
                    n.turn_to(yaw)
                    n.spin_for(1.0)
                p = n.pose
                c, s = math.cos(p[2]), math.sin(p[2])
                rx, ry = tx - p[0], ty - p[1]
                fx, fy = c * rx + s * ry, -s * rx + c * ry        # tag in base_footprint
                tape = (fx - BODY_X, fy)                           # back to body-centre frame for tag_check
                label = f"{a.prefix}_c{100 * tape[0]:.0f}_l{100 * tape[1]:.0f}_b{b:.0f}"
                print(f"stop {label}: tag body-centre ({tape[0]:.3f}, {tape[1]:.3f})")
                if a.dry_run:
                    continue
                for _ in range(a.shots):
                    out = subprocess.run([sys.executable, str(HERE / "tag_check.py"), "--label", label,
                                          "--tape", f"{tape[0]:.4f}", f"{tape[1]:.4f}"],
                                         capture_output=True, text=True, timeout=60).stdout.strip().splitlines()
                    print("   ", out[-1] if out else "(no output)")
    finally:
        n.stop()
        n.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
