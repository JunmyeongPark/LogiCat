"""Wait for a moving /cmd_vel, publish /estop after --after s, report how fast /cmd_vel and the wheels go to zero."""
import argparse, time, rclpy
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty
from rclpy.qos import QoSProfile, ReliabilityPolicy
ap = argparse.ArgumentParser(); ap.add_argument('--after', type=float, default=1.5); ap.add_argument('--out', help='dir for timeline.csv and result.txt'); a = ap.parse_args()
rclpy.init(); n = rclpy.create_node('estop_probe'); ev = []
n.create_subscription(TwistStamped, '/cmd_vel', lambda m: ev.append(('cmd', time.time(), m.twist.linear.x, m.twist.angular.z)), 50)
n.create_subscription(JointState, '/joint_states', lambda m: ev.append(('wheel', time.time(), *[v for nm, v in zip(m.name, m.velocity) if nm.startswith('wheel')])), 50)
pub = n.create_publisher(Empty, '/estop', QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
t_move = t_stop = None; t0 = time.time()
while time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.01)
    if t_move is None and any(e[0] == 'cmd' and abs(e[3]) + abs(e[2]) > 1e-3 for e in ev):
        t_move = time.time(); print('moving')
    if t_move and t_stop is None and time.time() - t_move >= a.after:
        pub.publish(Empty()); t_stop = time.time(); print('estop sent')
    if t_stop and time.time() - t_stop > 2.0:
        break
if not t_stop:
    print('no motion seen, estop not sent'); raise SystemExit(1)
after = [e for e in ev if e[1] >= t_stop]
z_cmd = next((e[1] for e in after if e[0] == 'cmd' and abs(e[2]) + abs(e[3]) < 1e-6), None)
z_wh = next((e[1] for e in after if e[0] == 'wheel' and all(abs(v) < 0.05 for v in e[2:])), None)
nz = sum(1 for e in after if e[0] == 'cmd' and abs(e[2]) + abs(e[3]) > 1e-6)
print(f'first zero /cmd_vel {((z_cmd or float("nan")) - t_stop) * 1e3:.0f} ms after estop, non-zero cmds after estop: {nz}')
print(f'wheel joint velocity < 0.05 rad/s at {((z_wh or float("nan")) - t_stop) * 1e3:.0f} ms after estop')
if a.out:
    import csv, os
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, 'timeline.csv'), 'w') as f:  # t relative to the estop
        w = csv.writer(f); w.writerow(('t_from_estop', 'kind', 'a', 'b'))
        for e in ev:
            w.writerow((e[1] - t_stop, e[0], *e[2:4]))
    open(os.path.join(a.out, 'result.txt'), 'w').write(
        f'estop_wall {t_stop}\nzero_cmd_ms {((z_cmd or float("nan")) - t_stop) * 1e3:.0f}\n'
        f'nonzero_cmds_after {nz}\nwheels_stopped_ms {((z_wh or float("nan")) - t_stop) * 1e3:.0f}\n')
