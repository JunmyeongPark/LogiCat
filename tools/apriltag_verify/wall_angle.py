"""Front wall from 30 lidar scans (per-beam median): perpendicular distance [m] and normal direction [deg]."""
import math, numpy as np, rclpy
from sensor_msgs.msg import LaserScan
from stop_measure import fit_wall
rclpy.init(); n = rclpy.create_node('wall_angle'); sc = []
n.create_subscription(LaserScan, '/scan', lambda m: sc.append(m), rclpy.qos.qos_profile_sensor_data)
while len(sc) < 32: rclpy.spin_once(n, timeout_sec=0.1)
s = sc[-1]; a = s.angle_min + np.arange(len(s.ranges)) * s.angle_increment
st = np.array([m.ranges for m in sc[-30:] if len(m.ranges) == len(s.ranges)], float); st[~np.isfinite(st) | (st <= 0.18)] = np.nan
R = np.nanmedian(st, 0); ok = np.isfinite(R)
pts = np.c_[R * np.cos(a) - 0.030, R * np.sin(a)][ok]
nrm, c, k = fit_wall(pts, np.array([1.0, 0.0]), half=0.5)
print(f"wall dist {c:.3f} m, normal {math.degrees(math.atan2(-nrm[1], -nrm[0])):+.1f} deg, {k} pts")
