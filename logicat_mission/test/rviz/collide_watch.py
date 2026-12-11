"""Sim collision watch: the robot footprint (mission_flow_world FOOT: x -0.21..0.10, half width 0.158, base_link)
at the map -> base_link pose against occupied /map cells (walls and boxes). Prints each contact with the pose, how
deep it is and whether the robot was turning in place (from /odom twist), and a summary on Ctrl-C."""
import math
import time

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

BACK, FRONT, HALF_W = -0.21, 0.10, 0.158


class Watch(Node):
    def __init__(self):
        super().__init__("collide_watch")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.occ = None
        self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
        self.twist = (0.0, 0.0)
        self.create_subscription(Odometry, "/odom", lambda m: setattr(
            self, "twist", (m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.create_timer(0.05, self.tick)
        self.in_contact, self.events = False, []
        xs = np.linspace(BACK, FRONT, 32)
        ys = np.linspace(-HALF_W, HALF_W, 32)
        self.edge = np.array([(x, -HALF_W) for x in xs] + [(x, HALF_W) for x in xs]
                             + [(BACK, y) for y in ys] + [(FRONT, y) for y in ys])
        gx, gy = np.meshgrid(xs, ys)
        self.fill = np.c_[gx.ravel(), gy.ravel()]

    def on_map(self, m):
        self.res, self.ox, self.oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
        self.w, self.h = m.info.width, m.info.height
        self.occ = np.asarray(m.data, np.int16).reshape(self.h, self.w) >= 50
        self.get_logger().info(f"map {self.w}x{self.h} @ {self.res:.3f} m, {int(self.occ.sum())} occupied cells")

    def tick(self):
        if self.occ is None:
            return
        try:
            t = self.tf.lookup_transform("map", "base_link", Time())
        except Exception:   # noqa: BLE001
            return
        x, y = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        pts = self.fill @ np.array([[c, s], [-s, c]]) + (x, y)
        ix = ((pts[:, 0] - self.ox) / self.res).astype(int)
        iy = ((pts[:, 1] - self.oy) / self.res).astype(int)
        ok = (ix >= 0) & (iy >= 0) & (ix < self.w) & (iy < self.h)
        hit = np.zeros(len(pts), bool)
        hit[ok] = self.occ[iy[ok], ix[ok]]
        v, wz = self.twist
        if hit.any() and not self.in_contact:
            kind = "TURN IN PLACE" if abs(v) < 0.02 and abs(wz) > 0.05 else ("driving" if abs(v) >= 0.02 else "still")
            msg = (f"CONTACT at ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg), {int(hit.sum())} footprint points in "
                   f"occupied cells, {kind} (v {v:.2f} m/s, w {wz:.2f} rad/s)")
            self.get_logger().warning(msg)
            self.events.append(msg)
        self.in_contact = bool(hit.any())


rclpy.init()
n = Watch()
try:
    rclpy.spin(n)
except KeyboardInterrupt:
    pass
print(f"{len(n.events)} contact(s)")
for e in n.events:
    print(" ", e)
