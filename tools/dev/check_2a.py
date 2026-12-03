"""2-A motion checks in the Isaac room against /isaac/ground_truth/pose.

1 m forward and 360 deg in place, closed loop on /odom at the teleop speeds (0.12 m/s, 0.65 rad/s);
/scan against ray casts on the known room boxes from the true pose; camera rates.
"""
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, LaserScan

# isaac_room boxes from sim/scene.py: (center xy, size xy); all taller than the scan plane.
BOXES = [((-2, 0), (.1, 4)), ((2, 0), (.1, 4)), ((0, 2), (4, .1)), ((0, -2), (4, .1)), ((1, .4), (.4, .3))]
SCAN_OFFSET = np.array([-0.024, 0.0, 0.132])  # base_scan in base_footprint (URDF)

rclpy.init()
n = rclpy.create_node('check_2a', parameter_overrides=[Parameter('use_sim_time', value=True)])
st = {}
n.create_subscription(Odometry, '/odom', lambda m: st.__setitem__('odom', m), 10)
n.create_subscription(PoseStamped, '/isaac/ground_truth/pose', lambda m: st.__setitem__('truth', m), 10)
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), qos_profile_sensor_data)
counts = {'color': [], 'depth': []}
n.create_subscription(Image, '/camera/color/image_raw', lambda m: counts['color'].append((time.monotonic(), m.width, m.height)), 5)
n.create_subscription(Image, '/camera/depth/image_rect_raw', lambda m: counts['depth'].append((time.monotonic(), m.width, m.height)), 5)
cmd = n.create_publisher(TwistStamped, '/cmd_vel', 10)


def spin(sec):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def odom():
    p = st['odom'].pose.pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def truth():
    p = st['truth'].pose
    return p.position.x, p.position.y, yaw_of(p.orientation)


def send(v, w):
    t = TwistStamped()
    t.header.stamp = n.get_clock().now().to_msg()
    t.header.frame_id = 'base_link'
    t.twist.linear.x, t.twist.angular.z = v, w
    cmd.publish(t)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def stop():
    for _ in range(5):
        send(0., 0.)
        spin(0.05)
    spin(1.5)


def forward(dist, v=0.12):
    x0, y0, _ = odom()
    while math.hypot(odom()[0] - x0, odom()[1] - y0) < dist:
        send(v if dist - math.hypot(odom()[0] - x0, odom()[1] - y0) > 0.05 else 0.05, 0.)
        spin(0.05)
    stop()


def rotate(angle, w=0.65):
    turned, last = 0., odom()[2]
    while abs(turned) < abs(angle):
        rest = abs(angle) - abs(turned)
        send(0., math.copysign(w if rest > 0.15 else 0.2, angle))
        spin(0.05)
        y = odom()[2]
        turned += wrap(y - last)
        last = y
    stop()
    return turned


def ray(ox, oy, a):
    dx, dy = math.cos(a), math.sin(a)
    best = math.inf
    for (cx, cy), (sx, sy) in BOXES:
        lo, hi = -math.inf, math.inf
        for o, d, c, s in ((ox, dx, cx, sx), (oy, dy, cy, sy)):
            if abs(d) < 1e-12:
                if not (c - s / 2 <= o <= c + s / 2):
                    lo, hi = 1, 0
                continue
            t1, t2 = (c - s / 2 - o) / d, (c + s / 2 - o) / d
            lo, hi = max(lo, min(t1, t2)), min(hi, max(t1, t2))
        if lo <= hi and lo > 0:
            best = min(best, lo)
    return best


def scan_check(label):
    spin(0.5)
    s, tp = st['scan'], st['truth'].pose
    q = tp.orientation
    w, x, y, z = q.w, q.x, q.y, q.z
    rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    origin = np.array([tp.position.x, tp.position.y, tp.position.z]) + rot @ SCAN_OFFSET
    yaw = yaw_of(q)
    meas = np.array(s.ranges)
    angles = s.angle_min + np.arange(len(meas)) * s.angle_increment
    exp = np.array([ray(origin[0], origin[1], yaw + a) for a in angles])
    ok = np.isfinite(exp) & np.isfinite(meas)
    err = np.abs(meas[ok] - exp[ok])
    shifts = {k: np.nanmedian(np.abs(np.roll(meas, k)[ok] - exp[ok])) for k in range(-4, 5)}
    best = min(shifts, key=shifts.get)
    print(f'[{label}] scan vs room geometry: {ok.sum()} beams, median |err| {np.median(err)*100:.1f} cm, '
          f'95% {np.percentile(err, 95)*100:.1f} cm, within 5 cm {np.mean(err < .05)*100:.0f}%, '
          f'best beam shift {best} ({best * math.degrees(s.angle_increment):+.1f} deg)')


spin(3.0)
for k in ('odom', 'truth', 'scan'):
    if k not in st:
        raise SystemExit(f'missing {k}')
print('camera color: %s, depth: %s' % (
    f"{len(counts['color'])} frames {counts['color'][-1][1]}x{counts['color'][-1][2]}" if counts['color'] else 'none',
    f"{len(counts['depth'])} frames {counts['depth'][-1][1]}x{counts['depth'][-1][2]}" if counts['depth'] else 'none'))
c0, d0 = len(counts['color']), len(counts['depth'])
w0 = time.monotonic()
spin(5.0)
dt = time.monotonic() - w0
print(f"camera rate (wall): color {(len(counts['color'])-c0)/dt:.1f} Hz, depth {(len(counts['depth'])-d0)/dt:.1f} Hz")
scan_check('start')

o0, t0 = odom(), truth()
forward(1.0)
o1, t1 = odom(), truth()
do = math.hypot(o1[0] - o0[0], o1[1] - o0[1])
dtr = math.hypot(t1[0] - t0[0], t1[1] - t0[1])
heading = math.degrees(math.atan2(t1[1] - t0[1], t1[0] - t0[0]))
print(f'forward: odom {do:.3f} m, truth {dtr:.3f} m (diff {(do-dtr)*100:+.1f} cm), truth moved toward {heading:+.1f} deg '
      f'(start yaw {math.degrees(t0[2]):+.1f}), yaw change odom {math.degrees(wrap(o1[2]-o0[2])):+.1f} truth {math.degrees(wrap(t1[2]-t0[2])):+.1f} deg')
scan_check('after forward')

o0, t0 = odom(), truth()
last_t, truth_turn = t0[2], 0.
turned = 0.
lastyaw = o0[2]
while abs(turned) < 2 * math.pi:
    rest = 2 * math.pi - abs(turned)
    send(0., 0.65 if rest > 0.15 else 0.2)
    spin(0.05)
    y = odom()[2]
    turned += wrap(y - lastyaw)
    lastyaw = y
    ty = truth()[2]
    truth_turn += wrap(ty - last_t)
    last_t = ty
stop()
turned += wrap(odom()[2] - lastyaw)
ty = truth()[2]
truth_turn += wrap(ty - last_t)
t1 = truth()
print(f'rotate: odom {math.degrees(turned):.1f} deg, truth {math.degrees(truth_turn):.1f} deg '
      f'(diff {math.degrees(turned - truth_turn):+.1f}), base drifted {math.hypot(t1[0]-t0[0], t1[1]-t0[1])*100:.1f} cm')
scan_check('after rotate')
n.destroy_node()
rclpy.shutdown()
