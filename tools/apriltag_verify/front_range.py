"""Median lidar range straight ahead (+-3 deg) over 30 scans, and the min in +-30 deg."""
import math, numpy as np, rclpy
from sensor_msgs.msg import LaserScan
rclpy.init(); n = rclpy.create_node('front_range'); sc = []
n.create_subscription(LaserScan, '/scan', lambda m: sc.append(m), rclpy.qos.qos_profile_sensor_data)
while len(sc) < 32: rclpy.spin_once(n, timeout_sec=0.1)
s = sc[-1]; a = np.arctan2(np.sin(s.angle_min + np.arange(len(s.ranges)) * s.angle_increment), np.cos(s.angle_min + np.arange(len(s.ranges)) * s.angle_increment))
st = np.array([m.ranges for m in sc[-30:] if len(m.ranges) == len(s.ranges)], float); st[~np.isfinite(st) | (st <= 0.18)] = np.nan
with np.errstate(all='ignore'): R = np.nanmedian(st, 0)
print(f"ahead {np.nanmedian(R[np.abs(a) < math.radians(3)]):.3f} m, min +-30 deg {np.nanmin(R[np.abs(a) < math.radians(30)]):.3f} m")
