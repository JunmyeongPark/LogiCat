"""Log truth pose, wheel/arm joint velocities and cmd_vel at ~20 Hz to CSV until killed."""
import math, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from sensor_msgs.msg import JointState
from rclpy.parameter import Parameter
rclpy.init(); n = rclpy.create_node('state_logger', parameter_overrides=[Parameter('use_sim_time', value=True)]); st = {'cmd': (0., 0.)}
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('t', m), 20)
n.create_subscription(JointState, '/isaac/joint_states', lambda m: st.__setitem__('j', dict(zip(m.name, zip(m.position, m.velocity)))), 20)
n.create_subscription(TwistStamped, '/cmd_vel', lambda m: st.__setitem__('cmd', (m.twist.linear.x, m.twist.angular.z)), 20)
f = open(sys.argv[1], 'w'); f.write('t,x,y,z_mm,roll,pitch,yaw,wl,wr,j2v,j3v,j4v,v,w\n')
last = 0
while rclpy.ok():
    rclpy.spin_once(n, timeout_sec=0.01)
    if 't' not in st or 'j' not in st: continue
    m = st['t']; t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if t - last < 0.05: continue
    last = t; q = m.pose.orientation; w, x, y, z = q.w, q.x, q.y, q.z
    roll = math.degrees(math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))); pitch = math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x))))); yaw = math.degrees(math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))
    j = st['j']; p = m.pose.position
    f.write(f'{t:.2f},{p.x:.4f},{p.y:.4f},{p.z*1000:.2f},{roll:.2f},{pitch:.2f},{yaw:.1f},{j["wheel_left_joint"][1]:.2f},{j["wheel_right_joint"][1]:.2f},'
            f'{j["joint2"][1]:.3f},{j["joint3"][1]:.3f},{j["joint4"][1]:.3f},{st["cmd"][0]:.3f},{st["cmd"][1]:.3f}\n'); f.flush()
