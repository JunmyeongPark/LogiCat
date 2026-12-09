#!/usr/bin/env python3
"""Republish /scan without the points that fall on the robot itself (inside its footprint).

On this Waffle MPX the LDS-03 sees part of the robot behind it (3-15 cm, robot-frame bearing
140-180 deg). Those points lie inside the footprint, so Nav2's collision_monitor ("approach")
thinks a collision is 0 s away and holds the speed at 0, and the costmaps mark the robot as an
obstacle. This node sets every reading whose point lands inside the footprint box (+ margin) to
inf and publishes the result on /scan_filtered. Nav2 (nav2.yaml) reads /scan_filtered.

The LiDAR pose in base_footprint is read once from TF, so URDF changes are picked up.

Run on the laptop (after `waffle`), before Nav2:
  python3 tools/scan_self_filter.py
"""
import argparse
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# nav2.yaml footprint [[-0.205,-0.16],[0.125,-0.16],[0.125,0.16],[-0.205,0.16]]
FOOTPRINT = (-0.205, 0.125, -0.16, 0.16)   # x_min, x_max, y_min, y_max in base_footprint


class ScanSelfFilter(Node):
    def __init__(self, src, dst, base, margin, footprint=FOOTPRINT):
        super().__init__('scan_self_filter')
        self.base = base
        x0, x1, y0, y1 = footprint
        self.box = (x0 - margin, x1 + margin, y0 - margin, y1 + margin)
        self.tf_buffer = Buffer()
        # the LiDAR pose in base_footprint is a fixed joint: listen to /tf_static only. Subscribing to /tf too made
        # this node parse every odom/joint TF (100+ Hz) and cost ~23 % of a Pi 4 core (2026-12-04)
        self.tf_listener = TransformListener(self.tf_buffer, self, static_only=True)
        self.lidar = None          # (x, y, yaw) of the scan frame in base
        self.pub = self.create_publisher(LaserScan, dst, qos_profile_sensor_data)
        self.create_subscription(LaserScan, src, self.cb, qos_profile_sensor_data)
        self.count = 0

    def lidar_pose(self, frame):
        if self.lidar is None:
            try:
                t = self.tf_buffer.lookup_transform(self.base, frame, Time()).transform
            except Exception as e:  # noqa: BLE001 - TF not there yet
                self.get_logger().info(f'waiting for TF {self.base} -> {frame}: {e}', throttle_duration_sec=2.0)
                return None
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.lidar = (t.translation.x, t.translation.y, yaw)
            self.get_logger().info(f'LiDAR in {self.base}: x={self.lidar[0]:.3f} y={self.lidar[1]:.3f} '
                                   f'yaw={math.degrees(yaw):.1f} deg; removing points inside x[{self.box[0]:.3f},'
                                   f'{self.box[1]:.3f}] y[{self.box[2]:.3f},{self.box[3]:.3f}]')
        return self.lidar

    def cb(self, m):
        pose = self.lidar_pose(m.header.frame_id)
        if pose is None:
            return
        lx, ly, lyaw = pose
        r = np.asarray(m.ranges, dtype=np.float32)
        a = m.angle_min + np.arange(r.size) * m.angle_increment + lyaw
        x, y = lx + r * np.cos(a), ly + r * np.sin(a)
        x0, x1, y0, y1 = self.box
        inside = np.isfinite(r) & (x > x0) & (x < x1) & (y > y0) & (y < y1)
        r = r.copy()
        r[inside] = np.inf
        m.ranges = r.tolist()
        self.pub.publish(m)
        self.count += 1
        if self.count == 1 or self.count % 600 == 0:
            self.get_logger().info(f'scan {self.count}: removed {int(inside.sum())} self points')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--src', default='/scan')
    ap.add_argument('--dst', default='/scan_filtered')
    ap.add_argument('--base', default='base_footprint')
    ap.add_argument('--margin', type=float, default=0.02, help='m added around the footprint')
    ap.add_argument('--footprint', type=float, nargs=4, default=FOOTPRINT, metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'),
                    help='robot box in the base frame, m')
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = ScanSelfFilter(args.src, args.dst, args.base, args.margin, tuple(args.footprint))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
