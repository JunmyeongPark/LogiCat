"""Watch an Auto SLAM run in the Project 3 map: explore/status, true path, known map area, stalls.

Ends on exploration_complete, on a stall (true pose moves < 5 cm in STALL sim-seconds), or after LIMIT wall
seconds. Then writes the map->world transform (TF map->base_footprint vs /isaac/ground_truth/pose) to OUT.
Usage: explore_monitor.py OUT.json [LIMIT_WALL_S] [STALL_SIM_S]
"""
import json
import math
import sys
import time

import numpy as np
import rclpy
import tf2_ros
from explore_lite_msgs.msg import ExploreStatus
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

out = sys.argv[1]
limit = float(sys.argv[2]) if len(sys.argv) > 2 else 900
stall_s = float(sys.argv[3]) if len(sys.argv) > 3 else 120
rclpy.init()
n = rclpy.create_node('explore_monitor', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {'status': [], 'path': 0.0}
latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(ExploreStatus, '/explore/status', lambda m: st['status'].append((n.get_clock().now().nanoseconds / 1e9, m.status)), latched)
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), latched)


def on_truth(m):
    p = m.pose.position
    if 'last' in st:
        st['path'] += math.hypot(p.x - st['last'][0], p.y - st['last'][1])
    st['last'] = (p.x, p.y)
    st['truth'] = m.pose


n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', on_truth, 10)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, n)
yaw = lambda q: math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def spin(s):
    e = time.monotonic() + s
    while time.monotonic() < e:
        rclpy.spin_once(n, timeout_sec=0.05)


spin(3)
w0 = time.monotonic()
t0 = n.get_clock().now().nanoseconds / 1e9
anchor, anchor_t = st['last'], t0
reason = 'time limit'
next_print = 0
while time.monotonic() - w0 < limit:
    spin(1.0)
    now = n.get_clock().now().nanoseconds / 1e9
    if math.hypot(st['last'][0] - anchor[0], st['last'][1] - anchor[1]) > 0.05:
        anchor, anchor_t = st['last'], now
    m = st.get('map')
    free = known = 0.0
    if m is not None:
        d = np.array(m.data)
        a = m.info.resolution ** 2
        free, known = np.sum((d >= 0) & (d < 50)) * a, np.sum(d >= 0) * a
    last_status = st['status'][-1][1] if st['status'] else '-'
    if time.monotonic() - w0 >= next_print:
        print(f'sim {now - t0:6.1f} s  wall {time.monotonic() - w0:5.0f} s  true ({st["last"][0]:.2f}, {st["last"][1]:.2f})  '
              f'path {st["path"]:.1f} m  map free {free:.1f} m2 known {known:.1f} m2  status {last_status}', flush=True)
        next_print += 30
    if any(s == 'exploration_complete' for _, s in st['status']):
        reason = 'exploration_complete'
        break
    if now - anchor_t > stall_s:
        reason = f'stalled: moved < 5 cm in {stall_s:.0f} sim-s'
        break
now = n.get_clock().now().nanoseconds / 1e9
print(f'END: {reason}; sim {now - t0:.1f} s, wall {time.monotonic() - w0:.0f} s, path {st["path"]:.1f} m', flush=True)
print('status log:', [(round(t - t0, 1), s) for t, s in st['status']])
tr = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
mx, my, mth = tr.transform.translation.x, tr.transform.translation.y, yaw(tr.transform.rotation)
p = st['truth']
wx, wy, wth = p.position.x, p.position.y, yaw(p.orientation)
a = wth - mth
tx = wx - (math.cos(a) * mx - math.sin(a) * my)
ty = wy - (math.sin(a) * mx + math.cos(a) * my)
json.dump({'tx': tx, 'ty': ty, 'yaw': a, 'reason': reason, 'sim_s': now - t0, 'path_m': st['path']}, open(out, 'w'))
print(f'map->world t=({tx:.3f}, {ty:.3f}) yaw={math.degrees(a):.2f} deg')
