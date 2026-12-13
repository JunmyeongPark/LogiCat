#!/usr/bin/env python3
"""ROS 2 round-trip test between two hosts on the same ROS_DOMAIN_ID.

pong (robot side) republishes /net_test/ping on /net_test/pong; ping (PC side) times each message with its own
monotonic clock, so the two hosts' clocks do not have to agree. Waits up to 20 s for discovery first.

  Pi:  python3 net_pingpong.py pong                       (Ctrl+C or `timeout 60` to stop)
  PC:  python3 net_pingpong.py ping HZ SIZE_BYTES COUNT   e.g. ping 20 64 200, ping 10 50000 100

Default QoS (reliable, depth 10), std_msgs/String. Prints time to match, received/sent and RTT
min / median / mean / p95 / max in ms. Results of 2026-12-12 on the robot LAN: 64 B at 20 Hz median 6.5 ms, 50 KB at 10 Hz median 27.5 ms.
"""
import statistics
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class Pong(Node):
    def __init__(self):
        super().__init__('net_test_pong')
        self.pub = self.create_publisher(String, '/net_test/pong', 10)
        self.create_subscription(String, '/net_test/ping', self.pub.publish, 10)


class Ping(Node):
    def __init__(self, hz, size, count):
        super().__init__('net_test_ping')
        self.pub = self.create_publisher(String, '/net_test/ping', 10)
        self.create_subscription(String, '/net_test/pong', self.on_pong, 10)
        self.sent, self.rtt, self.seq, self.count = {}, [], 0, count
        self.pad, self.period = 'x' * size, 1.0 / hz

    def on_pong(self, m):
        t = self.sent.pop(int(m.data.split(':', 1)[0]), None)
        if t is not None:
            self.rtt.append((time.monotonic() - t) * 1000)

    def tick(self):
        if self.seq < self.count:
            self.sent[self.seq] = time.monotonic()
            self.pub.publish(String(data=f'{self.seq}:{self.pad}'))
            self.seq += 1


def main():
    if len(sys.argv) < 2 or sys.argv[1] not in ('ping', 'pong') or (sys.argv[1] == 'ping' and len(sys.argv) < 5):
        sys.exit(__doc__)
    rclpy.init()
    if sys.argv[1] == 'pong':
        rclpy.spin(Pong())
        return
    hz, size, count = float(sys.argv[2]), int(sys.argv[3]), int(sys.argv[4])
    n = Ping(hz, size, count)
    t0 = time.monotonic()
    while (n.pub.get_subscription_count() == 0 or n.count_publishers('/net_test/pong') == 0) \
            and time.monotonic() - t0 < 20:
        rclpy.spin_once(n, timeout_sec=0.1)
    print(f'  매칭까지 {time.monotonic() - t0:.1f} s')
    n.create_timer(n.period, n.tick)
    end = None
    while True:
        rclpy.spin_once(n, timeout_sec=0.05)
        if n.seq >= count and end is None:
            end = time.monotonic() + 2.0
        if end and time.monotonic() > end:
            break
    r = sorted(n.rtt)
    if r:
        p = lambda q: r[min(len(r) - 1, int(q * len(r)))]  # noqa: E731
        print(f'  {size} B × {count} @ {hz:g} Hz: 받음 {len(r)}/{count}, RTT ms 최소 {r[0]:.1f} / 중앙 {p(.5):.1f}'
              f' / 평균 {statistics.mean(r):.1f} / p95 {p(.95):.1f} / 최대 {r[-1]:.1f}')
    else:
        print('  응답 없음')


main()
