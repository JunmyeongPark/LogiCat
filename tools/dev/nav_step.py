#!/usr/bin/env python3
"""Send one short Nav2 goal straight ahead of the robot, with a time limit and a LiDAR pre-check.

The goal is DIST metres ahead of the current map->base_link pose, same heading. Refuses to start when the
LiDAR lane ahead is shorter than DIST + 0.15 m. Cancels the goal on timeout or Ctrl+C (killing a plain
`ros2 action send_goal` does not cancel it, so Nav2 would keep driving).
Run on the Pi next to Nav2:  ssh ... 'python3 - 0.4 40' < nav_step.py     (args: DIST [TIMEOUT_S])
--to X Y YAW_DEG [TIMEOUT_S]: go to this map pose instead (e.g. back to a start pose printed by an earlier
run); no straight-lane check, the goal must be within 2.5 m. Prints epoch times of the goal and the end, for
matching with recorded bags.
"""
import math
import sys
import time

import rclpy
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

FRONT, REAR, HALF_WIDTH, SCAN_X = 0.100, -0.210, 0.158, -0.024  # Nav2 footprint (nav2.yaml)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def lane_clearance(msg):
    """Free distance ahead of the front bumper and behind the rear bumper, within the robot's width."""
    front = rear = math.inf
    for i, r in enumerate(msg.ranges):
        if math.isfinite(r) and msg.range_min < r < msg.range_max:
            a = msg.angle_min + i * msg.angle_increment
            x, y = SCAN_X + r * math.cos(a), r * math.sin(a)
            if abs(y) <= HALF_WIDTH + 0.02:
                if x > FRONT:
                    front = min(front, x - FRONT)
                elif x < REAR:
                    rear = min(rear, REAR - x)
    return front, rear


def main():
    argv = sys.argv[1:]
    to = None
    if '--to' in argv:
        i = argv.index('--to')
        to = tuple(float(v) for v in argv[i + 1:i + 4])
        argv = argv[:i] + argv[i + 4:]
    args = [a for a in argv if not a.startswith('--')]
    dist = float(args[0]) if args and to is None else 0.4
    limit = float(args[-1]) if (to is not None and args) else (float(args[1]) if len(args) > 1 else 40.0)
    skip_scan = '--skip-scan-check' in sys.argv  # mock tests only: there is no /scan
    if to is None and not 0.0 < dist <= 1.0:
        print('DIST must be in (0, 1] m')
        return 2
    rclpy.init()
    node = rclpy.create_node('nav_step')
    tf = Buffer()
    TransformListener(tf, node)
    scans = []
    node.create_subscription(LaserScan, '/scan', scans.append, qos_profile_sensor_data)
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    def pose(frame='map'):
        t = tf.lookup_transform(frame, 'base_link', rclpy.time.Time())
        return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)

    def odom_and_lane():
        """Independent motion evidence: wheel odometry and LiDAR distance to what is ahead and behind."""
        try:
            o = pose('odom')
        except Exception:  # noqa: BLE001
            o = None
        lane = lane_clearance(scans[-1]) if scans else (math.nan, math.nan)
        return o, lane

    deadline = time.monotonic() + 10.0
    start = None
    while time.monotonic() < deadline and (start is None or (not scans and not skip_scan)):
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            start = pose()
        except Exception:  # noqa: BLE001
            pass
    if start is None:
        print('ERROR: map -> base_link TF 없음 (Cartographer?)')
        return 1
    if not skip_scan:
        if not scans:
            print('ERROR: /scan 수신 없음')
            return 1
        front, _ = lane_clearance(scans[-1])
        print(f'앞 여유 {front:.2f} m')
        if to is None and front < dist + 0.15:
            print(f'중단: 앞 여유가 {dist + 0.15:.2f} m보다 짧음')
            return 1
    if not client.wait_for_server(timeout_sec=10.0):
        print('ERROR: navigate_to_pose 액션 서버 없음 (Nav2?)')
        return 1

    x0, y0, th0 = start
    odom0, lane0 = odom_and_lane()
    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    # Stamp 0 = "latest transform": with a current stamp, Nav2 transforms the goal at that exact time and fails
    # (error 102, extrapolation into the future) whenever map -> odom from the PC arrives late over Wi-Fi
    # (2026-12-02 16:29: latest map -> odom 0.2 s older than the goal stamp).
    if to is None:
        gx, gy, gth = x0 + dist * math.cos(th0), y0 + dist * math.sin(th0), th0
    else:
        gx, gy, gth = to[0], to[1], math.radians(to[2])
        if math.hypot(gx - x0, gy - y0) > 2.5:
            print('중단: 목표가 2.5 m보다 멂')
            return 1
    goal.pose.pose.position.x = gx
    goal.pose.pose.position.y = gy
    goal.pose.pose.orientation.z = math.sin(gth / 2)
    goal.pose.pose.orientation.w = math.cos(gth / 2)
    print(f'시작 ({x0:+.3f}, {y0:+.3f}, {math.degrees(th0):+.1f}°) -> 목표 '
          f'({gx:+.3f}, {gy:+.3f}, {math.degrees(gth):+.1f}°), 제한 {limit:.0f} s, 보냄 epoch {time.time():.2f}')

    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send, timeout_sec=10.0)
    handle = send.result()
    if handle is None or not handle.accepted:
        print('ERROR: 목표가 거절됨')
        return 1
    result = handle.get_result_async()
    t0 = time.monotonic()
    reason = None
    try:
        while not result.done():
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - t0 > limit:
                reason = 'timeout'
                break
    except KeyboardInterrupt:
        reason = 'Ctrl+C'
    if reason:
        print(f'{reason}: 목표 취소')
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, cancel, timeout_sec=5.0)
        rclpy.spin_until_future_complete(node, result, timeout_sec=5.0)
    elapsed = time.monotonic() - t0
    status = {GoalStatus.STATUS_SUCCEEDED: '성공', GoalStatus.STATUS_ABORTED: '실패(abort)',
              GoalStatus.STATUS_CANCELED: '취소됨'}.get(result.result().status if result.done() else -1, '알 수 없음')
    err = ''
    if result.done() and result.result().result.error_code:
        err = f' (error {result.result().result.error_code}: {result.result().result.error_msg})'
    settle = time.monotonic() + 1.5  # let the robot stop and a fresh scan arrive
    while time.monotonic() < settle:
        rclpy.spin_once(node, timeout_sec=0.05)
    x1, y1, th1 = pose()
    odom1, lane1 = odom_and_lane()
    moved = math.hypot(x1 - x0, y1 - y0)
    print(f'결과 {status}{err}, {elapsed:.1f} s (목표 허용 반경 안에 들면 도착으로 끝남), 끝 epoch {time.time():.2f}')
    print(f'  지도(Cartographer) 위치 변화 {moved:.3f} m, 끝 ({x1:+.3f}, {y1:+.3f}, {math.degrees(th1):+.1f}°), '
          f'목표까지 {math.hypot(goal.pose.pose.position.x - x1, goal.pose.pose.position.y - y1):.3f} m')
    if odom0 and odom1:
        print(f'  바퀴 odom 이동 {math.hypot(odom1[0] - odom0[0], odom1[1] - odom0[1]):.3f} m, '
              f'회전 {math.degrees(odom1[2] - odom0[2]):+.1f}°')
    print(f'  LiDAR 앞 여유 {lane0[0]:.2f} -> {lane1[0]:.2f} m ({lane1[0] - lane0[0]:+.2f}), '
          f'뒤 여유 {lane0[1]:.2f} -> {lane1[1]:.2f} m ({lane1[1] - lane0[1]:+.2f})')
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if status == '성공' else 1


if __name__ == '__main__':
    raise SystemExit(main())
