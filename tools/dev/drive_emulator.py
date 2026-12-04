#!/usr/bin/env python3
"""Mock rig only: turn /cmd_vel into what the real wheels do and send it to Nav2's loopback simulator.

Applies the OpenCR driver's 0.01 steps to linear x [m/s] and angular z [rad/s] (std::lround(v * 100),
turtlebot3_manipulation_hardware/src/opencr.cpp) and the measured wheel response: dead time 0.07 s, then a
first-order lag of 0.03 s (tools/dev/speed_fit.py, real robot 2026-12-02). Zero 0.5 s after the last command,
like diff_drive_controller's timeout. Publishes /cmd_vel_sim (TwistStamped) at 50 Hz on the node clock.
Started by nav2_mock_rig.sh (domain 96, RIG_DOMAIN); --ideal passes commands through unchanged.
"""
import collections
import math
import sys

import rclpy
from geometry_msgs.msg import TwistStamped

DEAD, TAU, TIMEOUT, RATE = 0.07, 0.03, 0.5, 50.0


def main():
    ideal = '--ideal' in sys.argv
    rclpy.init()
    node = rclpy.create_node('drive_emulator')
    pub = node.create_publisher(TwistStamped, 'cmd_vel_sim', 10)
    queue = collections.deque()  # (time, vx, wz) waiting out the dead time
    state = {'cmd': (0.0, 0.0), 'last': None, 'out': [0.0, 0.0]}

    def now():
        return node.get_clock().now().nanoseconds * 1e-9

    def on_cmd(msg):
        vx, wz = msg.twist.linear.x, msg.twist.angular.z
        if not ideal:
            vx, wz = round_half_away(vx * 100) / 100, round_half_away(wz * 100) / 100
        queue.append((now(), vx, wz))
        state['last'] = now()

    def tick():
        t = now()
        delay = 0.0 if ideal else DEAD
        while queue and t - queue[0][0] >= delay:
            state['cmd'] = queue.popleft()[1:]
        if state['last'] is None or t - state['last'] > TIMEOUT:
            state['cmd'] = (0.0, 0.0)
        out = state['out']
        k = 1.0 if ideal else 1.0 - math.exp(-1.0 / RATE / TAU)
        out[0] += k * (state['cmd'][0] - out[0])
        out[1] += k * (state['cmd'][1] - out[1])
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.angular.z = out
        pub.publish(msg)

    node.create_subscription(TwistStamped, 'cmd_vel', on_cmd, 10)
    node.create_timer(1.0 / RATE, tick)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    rclpy.try_shutdown()


def round_half_away(x):
    """std::lround: halves away from zero (Python's round() rounds halves to even)."""
    return math.floor(x + 0.5) if x >= 0 else -math.floor(-x + 0.5)


if __name__ == '__main__':
    main()
