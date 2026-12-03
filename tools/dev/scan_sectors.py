#!/usr/bin/env python3
"""Read-only: nearest LiDAR return per direction around the robot, in base_link (x forward, y left).

Used to check the scan's left/right handedness on the real robot without driving: put an object about
20-30 cm to one side and see which sector reports it. Points inside the body box are ignored. Sends nothing.
Run on the Pi (or the PC with the robot's domain) while bringup is up:  python3 scan_sectors.py
"""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

FRONT, REAR, HALF_WIDTH = 0.100, -0.210, 0.158  # Nav2 footprint (nav2.yaml)
SECTORS = [('앞', -20, 20), ('앞-왼쪽', 20, 70), ('왼쪽', 70, 110), ('뒤-왼쪽', 110, 160),
           ('뒤', 160, 200), ('뒤-오른쪽', -160, -110), ('오른쪽', -110, -70), ('앞-오른쪽', -70, -20)]


def main():
    rclpy.init()
    node = rclpy.create_node('scan_sectors')
    tf = Buffer()
    TransformListener(tf, node)
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    deadline = time.monotonic() + 10.0
    while not scans and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not scans:
        print('ERROR: /scan 수신 없음')
        return 1
    msg = scans[-1]
    try:
        t = None
        while t is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if tf.can_transform('base_link', msg.header.frame_id, rclpy.time.Time()):
                t = tf.lookup_transform('base_link', msg.header.frame_id, rclpy.time.Time(),
                                        timeout=Duration(seconds=0.5))
    except Exception as e:  # noqa: BLE001
        print(f'ERROR: TF base_link <- {msg.header.frame_id}: {e}')
        return 1
    if t is None:
        print(f'ERROR: TF base_link <- {msg.header.frame_id} 없음')
        return 1
    tr, q = t.transform.translation, t.transform.rotation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    flip = 1 - 2 * (q.x * q.x + q.y * q.y)  # z-axis alignment: -1 if the scan frame is upside down
    print(f'scan frame {msg.header.frame_id}: 위치 ({tr.x:+.3f}, {tr.y:+.3f}) m, yaw {math.degrees(yaw):+.1f}°, '
          f'z축 {"정상" if flip > 0 else "뒤집힘"}; angle_min {math.degrees(msg.angle_min):+.1f}°, '
          f'increment {math.degrees(msg.angle_increment):+.3f}°')
    best = {name: (math.inf, None) for name, _, _ in SECTORS}
    nearest = (math.inf, None)
    for i, r in enumerate(msg.ranges):
        if not (math.isfinite(r) and msg.range_min < r < msg.range_max):
            continue
        a = msg.angle_min + i * msg.angle_increment
        lx, ly = r * math.cos(a), r * math.sin(a) * (1 if flip > 0 else -1)
        x = tr.x + lx * math.cos(yaw) - ly * math.sin(yaw)
        y = tr.y + lx * math.sin(yaw) + ly * math.cos(yaw)
        if REAR - 0.01 <= x <= FRONT + 0.01 and abs(y) <= HALF_WIDTH + 0.01:
            continue
        bearing = math.degrees(math.atan2(y, x))
        d = math.hypot(x, y)
        if d < nearest[0]:
            nearest = (d, bearing)
        for name, lo, hi in SECTORS:
            b = bearing if lo >= -180 and hi <= 180 else (bearing + 360) % 360
            if name == '뒤':
                inside = abs(bearing) >= 160
            else:
                inside = lo <= b < hi
            if inside and d < best[name][0]:
                best[name] = (d, bearing)
    for name, _, _ in SECTORS:
        d, b = best[name]
        print(f'  {name:6s}: ' + ('점 없음' if d == math.inf else f'{d:.2f} m  (방위 {b:+.0f}°)'))
    print(f'가장 가까운 점: {nearest[0]:.2f} m, 방위 {nearest[1]:+.0f}° (+ = 왼쪽, - = 오른쪽)')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
