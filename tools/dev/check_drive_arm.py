"""Drive forward, then move joint1 and the gripper; report odom, front scan distance and joint tracking.

Usage: python3 check_drive_arm.py [--sim] [--speed 0.1] [--seconds 5]
"""
import argparse
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState, LaserScan
from trajectory_msgs.msg import JointTrajectoryPoint

p = argparse.ArgumentParser()
p.add_argument('--sim', action='store_true')
p.add_argument('--speed', type=float, default=0.1)
p.add_argument('--seconds', type=float, default=5.0)
a = p.parse_args()

rclpy.init()
n = rclpy.create_node('check_drive_arm', parameter_overrides=[Parameter('use_sim_time', value=a.sim)])
state = {'odom': None, 'scan': None, 'joints': None}
n.create_subscription(Odometry, '/odom', lambda m: state.__setitem__('odom', m), 10)
n.create_subscription(LaserScan, '/scan', lambda m: state.__setitem__('scan', m), qos_profile_sensor_data)
n.create_subscription(JointState, '/joint_states', lambda m: state.__setitem__('joints', m), 10)
cmd = n.create_publisher(TwistStamped, '/cmd_vel', 10)


def spin(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.05)


def front():
    s = state['scan']
    if s is None:
        return None
    vals = [r for i, r in enumerate(s.ranges)
            if abs(s.angle_min + i * s.angle_increment) < math.radians(3) and math.isfinite(r)]
    return sorted(vals)[len(vals) // 2] if vals else None


def pose():
    o = state['odom'].pose.pose
    q = o.orientation
    return o.position.x, o.position.y, math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2)))


spin(3.0)
if state['odom'] is None:
    raise SystemExit('no /odom')
x0, y0, yaw0 = pose()
f0 = front()
end = time.monotonic() + a.seconds
while time.monotonic() < end:
    t = TwistStamped()
    t.header.stamp = n.get_clock().now().to_msg()
    t.header.frame_id = 'base_link'
    t.twist.linear.x = a.speed
    cmd.publish(t)
    spin(0.1)
spin(2.0)  # cmd_vel_timeout 0.5 s stops the wheels
x1, y1, yaw1 = pose()
f1 = front()
print(f'odom: ({x0:.3f}, {y0:.3f}, {yaw0:.1f} deg) -> ({x1:.3f}, {y1:.3f}, {yaw1:.1f} deg), '
      f'distance {math.hypot(x1 - x0, y1 - y0):.3f} m, commanded {a.speed * a.seconds:.3f} m')
if f0 is not None and f1 is not None:
    print(f'scan front: {f0:.3f} -> {f1:.3f} m, closer by {f0 - f1:.3f} m')
else:
    print('scan front: no /scan')


def move(action, joints, targets, sec=3.0):
    client = ActionClient(n, FollowJointTrajectory, action)
    if not client.wait_for_server(timeout_sec=10):
        return f'{action}: no server'
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = joints
    goal.trajectory.points = [JointTrajectoryPoint(positions=targets, time_from_start=Duration(sec=int(sec)))]
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    handle = fut.result()
    if handle is None or not handle.accepted:
        return f'{action}: rejected'
    res = handle.get_result_async()
    rclpy.spin_until_future_complete(n, res, timeout_sec=sec + 15)
    spin(1.0)
    js = state['joints']
    got = [js.position[js.name.index(j)] for j in joints]
    code = res.result().result.error_code if res.result() else 'timeout'
    return f'{action}: error_code {code}, target {targets}, measured {[round(v, 3) for v in got]}'


print(move('/arm_controller/follow_joint_trajectory', ['joint1', 'joint2', 'joint3', 'joint4'], [0.4, -1.0, 0.7, 0.3]))
print(move('/gripper_controller/follow_joint_trajectory', ['gripper_left_joint'], [0.01]))
n.destroy_node()
rclpy.shutdown()
