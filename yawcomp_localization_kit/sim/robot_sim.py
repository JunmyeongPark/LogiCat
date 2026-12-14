#!/usr/bin/env python3
"""Fake robot for the kit simulation: only what the OpenCR and the LiDAR give, so our own localization and control
run unchanged on top (sim.launch.py).

  in : /cmd_vel (TwistStamped, after collision_monitor)
  out: /odom   wheel odometry 50 Hz (nav_msgs/Odometry, odom frame, starts at 0). Its heading drifts like real
               wheels (--wheel-yaw-error), imu_odom only takes the distance from it
       /imu    gyro 50 Hz (angular_velocity.z = true rate + bias + noise)
       /scan   LDS-03 like scan 10 Hz, ray cast on the map from base_scan (TF from the URDF), rear +-19 deg blind
       /joint_states  wheels and arm at 0 (for robot_state_publisher)
       /sim/truth_pose, /sim/truth_path  where the robot really is (map frame) - compare with AMCL in RViz
The wheels answer like the real ones (tools/dev/drive_emulator.py): driver 0.01 steps, 0.07 s dead time,
0.03 s lag, zero 0.5 s after the last command. The robot stops when its footprint box (--footprint, the kit's
FOOTPRINT) would overlap a wall, and the contact is logged.
Wall clock, no /clock. The sim world is the map frame: the robot starts at --x --y --yaw on the map.
"""
import argparse
import collections
import math
import sys
from pathlib import Path

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import Buffer, TransformListener

DEAD, TAU, TIMEOUT = 0.07, 0.03, 0.5


def load_map(path):
    meta = yaml.safe_load(Path(path).read_text())
    img = Path(meta['image'])
    if not img.is_absolute():
        img = Path(path).parent / img
    data = img.read_bytes()
    parts, i = [], 0
    while len(parts) < 4:                      # P5 header: magic, width, height, maxval (comments skipped)
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        parts.append(data[i:j])
        i = j
    if parts[0] != b'P5':
        raise RuntimeError(f'{img}: only binary PGM (P5) maps')
    w, h, maxval = int(parts[1]), int(parts[2]), int(parts[3])
    pix = np.frombuffer(data[i + 1:i + 1 + w * h], dtype=np.uint8).reshape(h, w).astype(float) / maxval
    occ = pix if meta.get('negate', 0) else 1.0 - pix
    grid = np.flipud(occ > meta.get('occupied_thresh', 0.65))   # row 0 = bottom (origin side)
    return grid, float(meta['resolution']), meta['origin'][:2]


def round_half_away(x):
    return math.floor(x + 0.5) if x >= 0 else -math.floor(-x + 0.5)


class RobotSim(Node):
    def __init__(self, a):
        super().__init__('robot_sim')
        self.a = a
        self.grid, self.res, self.origin = load_map(a.map)
        self.rng = np.random.default_rng(a.seed)
        self.x, self.y, self.yaw = a.x, a.y, math.radians(a.yaw)      # truth, map frame
        self.v = self.w = 0.0                                          # what the wheels do now
        self.cmd, self.last_cmd, self.queue = (0.0, 0.0), None, collections.deque()
        self.ox = self.oy = self.oyaw = 0.0                            # wheel odometry
        self.scan_xy = None                                            # base_scan in base_footprint (TF)
        self.blocked = False
        x0, x1, y0, y1 = (float(v) for v in a.footprint.split())
        step = self.res / 2                                            # points on the footprint outline
        nx_, ny_ = int((x1 - x0) / step) + 1, int((y1 - y0) / step) + 1
        self.box = ([(x0 + (x1 - x0) * k / nx_, y) for k in range(nx_ + 1) for y in (y0, y1)] +
                    [(x, y0 + (y1 - y0) * k / ny_) for k in range(ny_ + 1) for x in (x0, x1)])
        self.contacts = 0
        self.path = NavPath()
        self.path.header.frame_id = 'map'
        self.tf = Buffer()
        TransformListener(self.tf, self)

        self.pub_odom = self.create_publisher(Odometry, '/odom', 50)
        self.pub_imu = self.create_publisher(Imu, '/imu', qos_profile_sensor_data)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.pub_js = self.create_publisher(JointState, '/joint_states', 10)
        self.pub_truth = self.create_publisher(PoseStamped, '/sim/truth_pose', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(NavPath, '/sim/truth_path', latched)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.dt = 1.0 / 50
        self.create_timer(self.dt, self.step)
        self.create_timer(0.1, self.scan)
        self.create_timer(0.1, self.joints)
        self.create_timer(0.2, self.truth_path)
        self.joint_names = a.joints.split(',') if a.joints else []
        self.get_logger().info(f'fake robot at ({a.x:.2f}, {a.y:.2f}, {a.yaw:.0f} deg) on {a.map}: gyro bias '
                               f'{a.gyro_bias:+.4f} rad/s, wheel heading error {a.wheel_yaw_error * 100:+.1f} %'
                               f'{", ideal wheels" if a.ideal else ""}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_cmd(self, m):
        vx, wz = m.twist.linear.x, m.twist.angular.z
        if not self.a.ideal:
            vx, wz = round_half_away(vx * 100) / 100, round_half_away(wz * 100) / 100
        self.queue.append((self.now(), vx, wz))
        self.last_cmd = self.now()

    def occupied(self, x, y):
        i = int((y - self.origin[1]) / self.res)
        j = int((x - self.origin[0]) / self.res)
        h, w = self.grid.shape
        return not (0 <= i < h and 0 <= j < w) or bool(self.grid[i, j])

    def clear(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        return not any(self.occupied(x + c * bx - s * by, y + s * bx + c * by) for bx, by in self.box)

    def step(self):
        t, dt = self.now(), self.dt
        delay = 0.0 if self.a.ideal else DEAD
        while self.queue and t - self.queue[0][0] >= delay:
            self.cmd = self.queue.popleft()[1:]
        if self.last_cmd is None or t - self.last_cmd > TIMEOUT:
            self.cmd = (0.0, 0.0)
        k = 1.0 if self.a.ideal else 1.0 - math.exp(-dt / TAU)
        self.v += k * (self.cmd[0] - self.v)
        self.w += k * (self.cmd[1] - self.w)
        yaw = self.yaw + self.w * dt
        nx, ny = self.x + self.v * dt * math.cos(yaw), self.y + self.v * dt * math.sin(yaw)
        if self.clear(nx, ny, yaw):
            self.x, self.y, self.yaw, self.blocked = nx, ny, math.atan2(math.sin(yaw), math.cos(yaw)), False
            v, w = self.v, self.w
        else:                              # the wall holds the robot: no motion, the wheels report none either
            if not self.blocked:
                self.contacts += 1
                self.get_logger().warning(f'contact {self.contacts}: footprint touches a wall at ({self.x:.2f}, '
                                          f'{self.y:.2f}, {math.degrees(self.yaw):.0f} deg), robot held')
            self.blocked, v, w = True, 0.0, 0.0

        # wheel odometry: true distance, heading with the wheel error (track width / slip)
        w_wheel = w * (1.0 + self.a.wheel_yaw_error)
        self.oyaw += w_wheel * dt
        self.ox += v * dt * math.cos(self.oyaw)
        self.oy += v * dt * math.sin(self.oyaw)
        stamp = self.get_clock().now().to_msg()
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'odom', 'base_footprint'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.oyaw / 2), math.cos(self.oyaw / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w_wheel
        self.pub_odom.publish(o)

        g = Imu()
        g.header.stamp, g.header.frame_id = stamp, 'imu_link'
        g.orientation_covariance[0] = -1.0
        g.angular_velocity.z = w + self.a.gyro_bias + float(self.rng.normal(0, self.a.gyro_noise))
        self.pub_imu.publish(g)

        p = PoseStamped()
        p.header.stamp, p.header.frame_id = stamp, 'map'
        p.pose.position.x, p.pose.position.y = self.x, self.y
        p.pose.orientation.z, p.pose.orientation.w = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        self.pub_truth.publish(p)
        self.truth = p

    def scan(self):
        if self.scan_xy is None:
            try:
                tr = self.tf.lookup_transform('base_footprint', 'base_scan', rclpy.time.Time())
                self.scan_xy = (tr.transform.translation.x, tr.transform.translation.y)
                self.get_logger().info(f'LiDAR at x {self.scan_xy[0]:+.3f} y {self.scan_xy[1]:+.3f} (URDF)')
            except Exception:
                return                                   # robot_state_publisher not up yet
        n, rmin, rmax = 360, 0.12, 8.0
        ang = -math.pi + np.arange(n) * (2 * math.pi / n)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        sx = self.x + c * self.scan_xy[0] - s * self.scan_xy[1]
        sy = self.y + s * self.scan_xy[0] + c * self.scan_xy[1]
        r = np.arange(rmin, rmax, self.res / 3)
        th = self.yaw + ang
        px = sx + np.outer(np.cos(th), r)
        py = sy + np.outer(np.sin(th), r)
        j = ((px - self.origin[0]) / self.res).astype(int)
        i = ((py - self.origin[1]) / self.res).astype(int)
        h, w = self.grid.shape
        inside = (i >= 0) & (i < h) & (j >= 0) & (j < w)
        hit = np.zeros_like(inside)
        hit[inside] = self.grid[i[inside], j[inside]]
        first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
        ranges = np.where(first >= 0, r[np.maximum(first, 0)], np.inf)
        ranges = ranges + self.rng.normal(0, self.a.scan_noise, n) * np.isfinite(ranges)
        ranges[np.abs(ang) > math.pi - math.radians(19)] = np.inf   # arm base behind the LiDAR
        m = LaserScan()
        m.header.stamp, m.header.frame_id = self.get_clock().now().to_msg(), 'base_scan'
        m.angle_min, m.angle_increment = float(ang[0]), 2 * math.pi / n
        m.angle_max = float(ang[-1])
        m.scan_time, m.time_increment = 0.1, 0.0
        m.range_min, m.range_max = rmin, rmax
        m.ranges = ranges.astype(np.float32).tolist()
        self.pub_scan.publish(m)

    def joints(self):
        if not self.joint_names:
            return
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self.joint_names
        js.position = [0.0] * len(self.joint_names)
        self.pub_js.publish(js)

    def truth_path(self):
        if not hasattr(self, 'truth'):
            return
        poses = self.path.poses
        if not poses or math.hypot(poses[-1].pose.position.x - self.x, poses[-1].pose.position.y - self.y) > 0.01:
            poses.append(self.truth)
            del poses[:-5000]
        self.path.header.stamp = self.truth.header.stamp
        self.pub_path.publish(self.path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--map', required=True)
    ap.add_argument('--x', type=float, default=0.0)
    ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--yaw', type=float, default=0.0, help='deg')
    ap.add_argument('--gyro-bias', type=float, default=0.003, help='rad/s (imu_odom measures it while still)')
    ap.add_argument('--gyro-noise', type=float, default=0.002, help='rad/s per sample')
    ap.add_argument('--wheel-yaw-error', type=float, default=0.03, help='wheel heading scale error (0.03 = 3 %%)')
    ap.add_argument('--scan-noise', type=float, default=0.005, help='m')
    ap.add_argument('--footprint', default='-0.205 0.125 -0.16 0.16', help='x_min x_max y_min y_max [m]')
    ap.add_argument('--ideal', action='store_true', help='wheels follow the command at once')
    ap.add_argument('--joints', default='', help='comma separated movable joints for /joint_states')
    ap.add_argument('--seed', type=int, default=1)
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=[sys.argv[0]] + ros_args)
    node = RobotSim(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
