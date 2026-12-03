#!/usr/bin/env python3
"""Wheels-lifted speed sweep: step /cmd_vel setpoints and record /odom, for speed_fit.py.

THE ROBOT MUST BE ON A BOX WITH BOTH WHEELS OFF THE GROUND (--lifted is required). Run on the Pi with the
bringup up and Nav2 OFF. For each setpoint it sends TwistStamped /cmd_vel at 20 Hz for HOLD s, then zero
for REST s. Order: forward, reverse, turn left, turn right. Setpoints include values that are not whole
centi-units (0.015 m/s, 0.025 rad/s ...): the driver sends OpenCR whole 0.01 units (truncated before the
2026-12-02 evening driver change, rounded since). --rounding runs 12 setpoints well away from a half unit
(0.018, 0.078 ...), where truncation and rounding differ by a whole unit, to check which one the robot runs.
Refuses to start when another node publishes /cmd_vel (Nav2, teleop) or /odom is missing; stops when /odom
goes silent for 1 s. Ctrl+C, an error or the end always sends zero commands before exiting.
Writes CSV rows per /odom message: t (s since start, odom stamp), seg, v_cmd, w_cmd, t_step, x, y, yaw, vx, wz
(seg = setpoint index, -1 while resting; t_step = when the current command started, same clock as t;
vx, wz are diff_drive's odom twist).
Usage on the Pi:  python3 speed_sweep.py --lifted OUT.csv [--hold 3] [--rest 1.5] [--quick | --rounding]
"""
import argparse
import csv
import math
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry

FORWARD = [0.01, 0.015, 0.02, 0.025, 0.03, 0.05, 0.08, 0.10, 0.15, 0.20, 0.26]
REVERSE = [-0.01, -0.02, -0.03, -0.05, -0.08, -0.10, -0.15, -0.20]
TURN = [0.025, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0, 1.5, 1.82]
QUICK_V, QUICK_W = [0.015, 0.05, 0.08, 0.15, 0.26], [0.05, 0.2, 0.4, 1.0, 1.82]
ROUND_V, ROUND_RV, ROUND_W = [0.018, 0.038, 0.078, 0.15], [-0.018, -0.078], [0.018, 0.078, 0.388]
RATE = 20.0


def schedule(mode):
    v, rv, w = {'quick': (QUICK_V, [-x for x in QUICK_V[:4]], QUICK_W),
                'rounding': (ROUND_V, ROUND_RV, ROUND_W)}.get(mode, (FORWARD, REVERSE, TURN))
    return [(x, 0.0) for x in v] + [(x, 0.0) for x in rv] + [(0.0, x) for x in w] + [(0.0, -x) for x in w]


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('out')
    ap.add_argument('--lifted', action='store_true', help='confirm both wheels are off the ground')
    ap.add_argument('--hold', type=float, default=3.0)
    ap.add_argument('--rest', type=float, default=1.5)
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument('--quick', action='store_true', help='5 setpoints per direction instead of 8-12')
    mode.add_argument('--rounding', action='store_true', help='12 setpoints that tell truncation from rounding')
    a = ap.parse_args()
    if not a.lifted:
        sys.exit('refusing: put the robot on a box with both wheels off the ground and pass --lifted')
    steps = schedule('quick' if a.quick else 'rounding' if a.rounding else 'full')
    total = len(steps) * (a.hold + a.rest)
    rclpy.init()
    node = rclpy.create_node('speed_sweep')
    st = {'last': None, 'rows': [], 't0': None, 'seg': -1, 'cmd': (0.0, 0.0), 't_step': 0.0}

    def on_odom(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if st['t0'] is None:
            return
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        st['rows'].append((t - st['t0'], st['seg'], st['cmd'][0], st['cmd'][1], st['t_step'], p.x, p.y, yaw,
                           m.twist.twist.linear.x, m.twist.twist.angular.z))
        st['last'] = time.monotonic()

    node.create_subscription(Odometry, '/odom', on_odom, 50)
    end = time.monotonic() + 3.0  # discovery
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    others = node.count_publishers('/cmd_vel')
    if others:
        sys.exit(f'refusing: {others} other publisher(s) on /cmd_vel (stop Nav2/teleop first)')
    pub = node.create_publisher(TwistStamped, '/cmd_vel', 10)
    st['t0'] = node.get_clock().now().nanoseconds * 1e-9
    st['last'] = None
    end = time.monotonic() + 5.0
    while st['last'] is None and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if st['last'] is None:
        sys.exit('refusing: no /odom (is the bringup running on this domain?)')

    def send(v, w):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = v, w
        pub.publish(msg)

    def run(duration, seg, v, w):
        st['seg'], st['cmd'] = seg, (v, w)
        st['t_step'] = node.get_clock().now().nanoseconds * 1e-9 - st['t0']  # stamp of the first new command
        stop_at = time.monotonic() + duration
        next_tx = time.monotonic()
        while time.monotonic() < stop_at:
            if time.monotonic() >= next_tx:
                send(v, w)
                next_tx += 1.0 / RATE
            rclpy.spin_once(node, timeout_sec=0.005)
            if time.monotonic() - st['last'] > 1.0:
                raise RuntimeError('/odom silent for 1 s')

    print(f'{len(steps)} setpoints, about {total:.0f} s. Ctrl+C stops the wheels.', flush=True)
    reason = 'done'
    try:
        run(1.0, -1, 0.0, 0.0)
        for i, (v, w) in enumerate(steps):
            print(f'  [{i + 1:2d}/{len(steps)}] v {v:+.3f} m/s  w {w:+.3f} rad/s', flush=True)
            run(a.hold, i, v, w)
            run(a.rest, -1, 0.0, 0.0)
    except KeyboardInterrupt:
        reason = 'interrupted'
    except RuntimeError as e:
        reason = str(e)
    finally:
        st['seg'], st['cmd'] = -1, (0.0, 0.0)
        for _ in range(10):
            send(0.0, 0.0)
            time.sleep(0.05)
        with open(a.out, 'w', newline='') as f:
            wr = csv.writer(f)
            wr.writerow(['t', 'seg', 'v_cmd', 'w_cmd', 't_step', 'x', 'y', 'yaw', 'vx', 'wz'])
            wr.writerows(st['rows'])
        print(f'{reason}: {len(st["rows"])} odom rows -> {a.out}', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
