#!/usr/bin/env python3
"""Pass /scan_filtered on to /scan_amcl at a fixed average rate, so AMCL updates on a clock instead of on motion.

AMCL normally updates when the robot has moved update_min_d (5 cm) or turned update_min_a (0.1 rad): every
~0.3 s driving, ~0.22 s turning, never standing still (long run 2026-12-04). With update_min_d = update_min_a = 0
it updates on every scan it gets, so feeding it scans at N Hz gives N AMCL updates per second whatever the robot
does. The LDS-03 sends ~10 Hz, so 4 Hz is reached on average (alternately every 2nd and 3rd scan, 0.2 / 0.3 s).

Started by navigation.launch.py amcl_hz:=4 (or by hand: python3 scan_throttle.py --hz 4).
"""
import argparse

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--hz', type=float, default=4.0)
    ap.add_argument('--input', default='/scan_filtered')
    ap.add_argument('--output', default='/scan_amcl')
    a, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args)
    node = Node('scan_throttle')
    pub = node.create_publisher(LaserScan, a.output, qos_profile_sensor_data)
    period = 1.0 / a.hz
    st = {'due': None, 'n_in': 0, 'n_out': 0}

    def on_scan(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        st['n_in'] += 1
        if st['due'] is None:
            st['due'] = t
        if t >= st['due'] - 0.03:                    # half a scan period early is still "on time"
            pub.publish(m)
            st['n_out'] += 1
            st['due'] += period
            if st['due'] < t:                         # fell behind (scan gap): restart the clock
                st['due'] = t + period

    def status():
        node.get_logger().info(f'{st["n_in"] / 10:.1f} Hz in -> {st["n_out"] / 10:.1f} Hz out ({a.output})')
        st['n_in'] = st['n_out'] = 0

    node.create_subscription(LaserScan, a.input, on_scan, qos_profile_sensor_data)
    node.create_timer(10.0, status)
    node.get_logger().info(f'{a.input} -> {a.output} at {a.hz:g} Hz')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
