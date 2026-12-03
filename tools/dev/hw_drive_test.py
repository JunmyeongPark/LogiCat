"""Wheels-lifted drive test: forward, backward, turn left, turn right (3 s each, 2 s stops).
Reports mean wheel joint velocities and odom change per segment."""
import math, time
import numpy as np, rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
rclpy.init(); n = rclpy.create_node('hw_drive_test'); st = {'js': []}
n.create_subscription(JointState, '/joint_states', lambda m: st['js'].append(dict(zip(m.name, m.velocity))), 50)
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m.pose.pose), 50)
pub = n.create_publisher(TwistStamped, '/cmd_vel', 10)
yaw = lambda q: math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y**2+q.z**2))
def spin(s, v=0., w=0.):
    e = time.monotonic() + s
    while time.monotonic() < e:
        t = TwistStamped(); t.header.stamp = n.get_clock().now().to_msg(); t.header.frame_id = 'base_link'
        t.twist.linear.x, t.twist.angular.z = v, w; pub.publish(t)
        end = time.monotonic() + 0.1
        while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=0.01)
spin(2)
for name, v, w in (('forward 0.05 m/s', .05, 0.), ('backward 0.05 m/s', -.05, 0.), ('turn left 0.3 rad/s', 0., .3), ('turn right 0.3 rad/s', 0., -.3)):
    o0 = st['odom']; st['js'].clear()
    spin(3, v, w)
    js = st['js'][len(st['js'])//4:]  # skip the ramp-up
    wl = np.mean([j['wheel_left_joint'] for j in js]); wr = np.mean([j['wheel_right_joint'] for j in js])
    o1 = st['odom']
    dx = o1.position.x - o0.position.x; dy = o1.position.y - o0.position.y
    dyaw = math.degrees((yaw(o1.orientation) - yaw(o0.orientation) + math.pi) % (2*math.pi) - math.pi)
    el, er = (v - w*0.144)/0.033, (v + w*0.144)/0.033
    print(f'{name:22s} wheel L {wl:+.2f} R {wr:+.2f} rad/s (expected {el:+.2f} {er:+.2f}); odom d=({dx:+.3f}, {dy:+.3f}) m, dyaw {dyaw:+.1f} deg', flush=True)
    spin(2)
