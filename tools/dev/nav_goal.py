"""Send one NavigateToPose goal given in Isaac world coordinates; report the true final pose error.

The world goal is converted to the live Cartographer map frame with T_world_map from TF map->base_footprint
and /isaac/ground_truth/pose at the start. Usage: nav_goal.py X Y YAW_DEG
"""
import math
import sys
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.parameter import Parameter

gx, gy, gth = float(sys.argv[1]), float(sys.argv[2]), math.radians(float(sys.argv[3]))
rclpy.init()
n = rclpy.create_node('nav_goal', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {}
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('t', m.pose), 10)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, n)
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
wrap = lambda a: (a + math.pi) % (2 * math.pi) - math.pi


def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e:
        rclpy.spin_once(n, timeout_sec=0.02)


client = ActionClient(n, NavigateToPose, 'navigate_to_pose')
if not client.wait_for_server(timeout_sec=60):
    raise SystemExit('no navigate_to_pose server')
spin(2)
tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
mx, my, mth = tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation)
p = st['t']
wx, wy, wth = p.position.x, p.position.y, yaw(p.orientation)
a = wth - mth
tx = wx - (math.cos(a) * mx - math.sin(a) * my)
ty = wy - (math.sin(a) * mx + math.cos(a) * my)
# world -> map
dx, dy = gx - tx, gy - ty
lx, ly = math.cos(-a) * dx - math.sin(-a) * dy, math.sin(-a) * dx + math.cos(-a) * dy
lth = wrap(gth - a)
print(f'start world ({wx:.2f}, {wy:.2f}, {math.degrees(wth):.0f} deg); goal world ({gx:.2f}, {gy:.2f}, {math.degrees(gth):.0f} deg) '
      f'= map ({lx:.2f}, {ly:.2f}, {math.degrees(lth):.0f} deg)', flush=True)
goal = NavigateToPose.Goal()
goal.pose.header.frame_id = 'map'
goal.pose.header.stamp = n.get_clock().now().to_msg()
goal.pose.pose.position.x, goal.pose.pose.position.y = lx, ly
goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(lth / 2), math.cos(lth / 2)
fb = {}
fut = client.send_goal_async(goal, feedback_callback=lambda m: fb.__setitem__('f', m.feedback))
rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
h = fut.result()
if not h or not h.accepted:
    raise SystemExit('goal rejected')
t0 = n.get_clock().now()
res = h.get_result_async()
rclpy.spin_until_future_complete(n, res, timeout_sec=300)
spin(1.0)
r = res.result()
p = st['t']
ex, ey, eth = p.position.x - gx, p.position.y - gy, wrap(yaw(p.orientation) - gth)
dur = (n.get_clock().now() - t0).nanoseconds / 1e9
f = fb.get('f')
print(f'result status {r.status if r else "timeout"} (4 = succeeded), error_code {r.result.error_code if r else "-"}; '
      f'sim time {dur:.1f} s, recoveries {f.number_of_recoveries if f else "-"}, distance remaining {f.distance_remaining if f else 0:.2f} m')
print(f'true final pose ({p.position.x:.3f}, {p.position.y:.3f}, {math.degrees(yaw(p.orientation)):.1f} deg): '
      f'xy error {math.hypot(ex, ey) * 100:.1f} cm, yaw error {math.degrees(eth):+.1f} deg (goal checker 25 cm, 14.3 deg)')
tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
mx, my, mth = tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation)
sx, sy = tx + math.cos(a) * mx - math.sin(a) * my, ty + math.sin(a) * mx + math.cos(a) * my
print(f'SLAM estimate vs truth at the end (drift during this goal): '
      f'{math.hypot(sx - p.position.x, sy - p.position.y) * 100:.1f} cm, yaw {math.degrees(wrap(yaw(p.orientation) - mth - a)):+.1f} deg; '
      f'Nav2 own view: {math.hypot(mx - lx, my - ly) * 100:.1f} cm from goal')
