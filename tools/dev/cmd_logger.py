"""Log /cmd_vel (TwistStamped) linear.x and angular.z with receive time."""
import sys, time, rclpy
from geometry_msgs.msg import TwistStamped
rclpy.init(); n = rclpy.create_node('cmd_logger'); f = open(sys.argv[1], 'w'); f.write('t,v,w\n')
n.create_subscription(TwistStamped, '/cmd_vel', lambda m: (f.write(f'{time.monotonic():.3f},{m.twist.linear.x:.4f},{m.twist.angular.z:.4f}\n'), f.flush()), 50)
rclpy.spin(n)
