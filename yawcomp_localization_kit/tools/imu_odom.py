#!/usr/bin/env python3
"""A-1: odometry with the distance from the wheel encoders and the rotation from the IMU gyro (laptop).

Why: on the carpet the wheels slip in turns. The body really turns only 86 % (left) / 93 % (right) of what the
wheels say, and drifts right by about 0.6 deg/s going straight, which the encoders cannot see (step tests,
2026-12-03). The wheel odometry heading is therefore wrong in every curve, AMCL has to pull it back (pose jumps),
and the largest path errors were in right turns. The gyro measures the real body rotation.

  heading  psi += (gyro_z - bias) * dt           every IMU message (about 50 Hz)
  distance ds = wheel odometry step along the wheel heading (exactly what diff_drive_controller integrated)
  position x += ds * cos(psi_mid), y += ds * sin(psi_mid)
  bias     averaged from the gyro while the wheels stand still (first --bias-time s, then whenever stopped)

Output: TF odom -> base_footprint (replaces the diff_drive_controller one, so start the Pi with odom_tf:=false)
and nav_msgs/Odometry on /odom_imu. The wheel /odom topic stays as it is.

  [Pi]     ros2 launch turtlebot3_manipulation_bringup robot.launch.py arm_torque:=false odom_tf:=false
  [laptop] python3 imu_odom.py                 (keep the robot still for the first 2 s)
  compare only, no TF (with the normal wheel TF on):  python3 imu_odom.py --no-tf
  offline on a recording:                            python3 imu_odom.py --bag bags/slam_rec_1204_1233
"""
import argparse
import math
import sys
from bisect import bisect_left
from collections import deque


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def quat_yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class ImuOdom:
    """Pure Python core (no ROS): feed imu(t, wz) and wheel(t, x, y, yaw, v, w); read pose()."""

    def __init__(self, bias_time=2.0, still_v=0.002, still_w=0.005, bias_alpha=0.01, gain=1.0):
        self.bias_time, self.still_v, self.still_w, self.alpha, self.gain = bias_time, still_v, still_w, bias_alpha, gain
        self.bias = None
        self.bias_sum, self.bias_n, self.t_first = 0.0, 0, None
        self.psi = None                    # gyro heading (set from the first wheel message)
        self.t_imu = None
        self.hist = deque(maxlen=400)       # (t, psi) for interpolation at wheel stamps
        self.wheel = None                   # last wheel pose (x, y, yaw)
        self.x = self.y = 0.0
        self.still = True
        self.wz = 0.0
        self.psi_prev = None
        self.turned = 0.0
        self.ema_bias = True                # False with A-2: the corrector owns the bias after the start
        self.yaw_offset = 0.0               # A-2 (flow chart Yaw compensation): psi = psi_gyro + delta

    def ready(self):
        return self.bias is not None and self.psi is not None

    def imu(self, t, wz):
        if self.t_first is None:
            self.t_first = t
        if self.still and (self.bias is None or self.ema_bias):   # bias from the gyro while the wheels stand still
            if self.bias is None:
                self.bias_sum += wz
                self.bias_n += 1
                if t - self.t_first >= self.bias_time and self.bias_n > 20:
                    self.bias = self.bias_sum / self.bias_n
            else:
                self.bias += self.alpha * (wz - self.bias)
        if self.bias is None or self.psi is None:
            self.t_imu = t
            return
        if self.t_imu is not None and t > self.t_imu:
            self.wz = self.gain * (wz - self.bias)
            self.psi += self.wz * (t - self.t_imu)
            self.turned += self.wz * (t - self.t_imu)            # signed total turn (for the A-2 scale fit)
        self.t_imu = t
        self.hist.append((t, self.psi))

    def psi_at(self, t):
        if not self.hist:
            return self.psi
        ts = [h[0] for h in self.hist]
        k = bisect_left(ts, t)
        if k <= 0:
            return self.hist[0][1]
        if k >= len(ts):
            return self.hist[-1][1]
        (t0, p0), (t1, p1) = self.hist[k - 1], self.hist[k]
        return p0 + (p1 - p0) * (t - t0) / max(t1 - t0, 1e-9)

    def wheel_step(self, t, x, y, yaw, v, w):
        self.still = abs(v) < self.still_v and abs(w) < self.still_w
        if self.wheel is None:
            self.wheel = (x, y, yaw)
            self.x, self.y = x, y
            self.psi = yaw
            self.psi_prev = yaw
            self.hist.clear()
            return False
        px, py, pyaw = self.wheel
        self.wheel = (x, y, yaw)
        if not self.ready():
            self.x, self.y, self.psi = x, y, yaw
            self.psi_prev = yaw
            return False
        dx, dy = x - px, y - py
        mid_w = pyaw + 0.5 * wrap(yaw - pyaw)
        ds = dx * math.cos(mid_w) + dy * math.sin(mid_w)          # forward step of the wheels
        dl = -dx * math.sin(mid_w) + dy * math.cos(mid_w)         # sideways (about 0)
        psi = self.psi_at(t) + self.yaw_offset
        mid = self.psi_prev + 0.5 * (psi - self.psi_prev)
        self.x += ds * math.cos(mid) - dl * math.sin(mid)
        self.y += ds * math.sin(mid) + dl * math.cos(mid)
        self.psi_prev = psi
        return True

    def pose(self):
        return self.x, self.y, wrap(self.psi_prev if self.psi_prev is not None else 0.0)


class YawComp:
    """A-2 as in the team's localization flow chart (Time sync -> Yaw compensation), on top of A-1.

        delta = psi_ref(k-1) - psi_gyro(k-1)        both at the reference's time stamp (time sync)
        psi(k) = psi_gyro(k) + delta                the odometry integrates with this heading
    delta follows a new value only by `gain` (0.1 = 10 % per reference sample) and a value jumping more than
    `max_jump` from the current delta is dropped.
    Reference ('ref'):
      lidar  the flow chart: robot yaw from the scan's wall directions (walls at 0/90 deg, yaw_compensation_node
             .wall_angle / lidar_yaw), every scan. Independent of AMCL. The first good scan sets delta outright
             (the robot may start several degrees off the walls, more than max_jump).
      amcl   the same with AMCL's heading (/amcl_pose) as psi_ref, every AMCL update.
    psi_gyro is the pure gyro heading (ImuOdom.psi_at), so delta never feeds back into its own input.
    """

    def __init__(self, core, ref='lidar', gain=0.1, max_jump=math.radians(5.0), min_quality=0.35,
                 max_rate=0.15, deskew=-1.0):
        self.core, self.ref, self.gain, self.max_jump, self.min_quality = core, ref, gain, max_jump, min_quality
        # lidar: skip scans while turning faster than max_rate [rad/s] (the wall fit is off by degrees then), and
        # correct the scan skew with deskew = -1 (the LDS-03 beams run the other way; +1 doubled the error,
        # gyro_rec_v21204_1617: mean 2.90 deg with +1, 1.79 with -1 and 0.15 rad/s)
        self.max_rate = max_rate
        self.deskew = deskew                # lidar: sign of the per-beam rotation correction (0 = none)
        self.delta = None
        self.stats = dict(used=0, jump=0, quality=0)
        self.log = []                       # (t, delta)

    def _update(self, t, psi_ref, psi_g):
        new = wrap(psi_ref - psi_g)
        if self.delta is None:
            self.delta = new
        else:
            change = wrap(new - self.delta)
            if abs(change) > self.max_jump:
                self.stats['jump'] += 1
                return
            self.delta = wrap(self.delta + self.gain * change)
        self.stats['used'] += 1
        self.core.yaw_offset = self.delta
        self.log.append((t, self.delta))

    def scan(self, t, ranges, angle_min, angle_increment, range_min, range_max, time_increment=0.0):
        if self.ref != 'lidar' or not self.core.ready():
            return
        from yaw_compensation_node import lidar_yaw, wall_angle
        if self.max_rate is not None and abs(self.core.wz) > self.max_rate:
            self.stats['quality'] += 1
            return
        psi_g = self.core.psi_at(t)
        wall, q = wall_angle(ranges, angle_min, angle_increment, range_min, range_max,
                             rotation_per_beam=self.deskew * self.core.wz * time_increment)
        if wall is None or q < self.min_quality:
            self.stats['quality'] += 1
            return
        guess = psi_g + (self.delta if self.delta is not None else 0.0)
        self._update(t, lidar_yaw(wall, guess), psi_g)

    def amcl(self, t, yaw):
        if self.ref != 'amcl' or not self.core.ready():
            return
        self._update(t, yaw, self.core.psi_at(t))


class DriftCorrector:
    """A-2: correct the gyro's slow errors from the map -> odom yaw that AMCL publishes. Never moves the odom heading.

    theta = yaw of map -> odom = (map heading) - (odom heading). If the gyro rate used by the odometry is off by a
    bias e and a scale error s (used = true + e + s * true), theta drifts as
        theta = a - e * t - s * turned          (turned = signed total gyro turn)
    Samples are taken only while the robot stands still (one median per stop of >= `min_stop` s): while it turns,
    AMCL lags (it updates every 0.1 rad), which in short windows looked like a scale error of the wrong sign and
    made the first version worse (14-min AMCL recording, 2026-12-04). When `min_samples` stops spanning `min_span`
    s are collected: least-squares fit of a, b = -e, c = -s, move the gyro bias and scale a fraction k towards
    removing them (limited per step) and start collecting again. The odom heading itself is never changed, so AMCL
    sees no jump and there is no correction loop; only the future drift shrinks.
    """

    def __init__(self, k=0.5, min_stop=1.0, min_samples=5, min_span=60.0, max_db=0.002, max_ds=0.02,
                 min_turn=math.radians(90)):
        self.k, self.min_stop, self.min_samples, self.min_span = k, min_stop, min_samples, min_span
        self.max_db, self.max_ds, self.min_turn = max_db, max_ds, min_turn
        self.samples = []                  # (t, theta, turned) one per stop
        self.stop = []                     # thetas of the current stop
        self.t_stop = None
        self.last = None
        self.log = []                      # (t, bias, gain, e_est, s_est)

    def add(self, t, theta, core):
        if self.last is not None:
            theta = self.last + wrap(theta - self.last)         # unwrap
        self.last = theta
        if core.still:
            if self.t_stop is None:
                self.t_stop, self.stop = t, []
            self.stop.append(theta)
            return
        if self.t_stop is not None and t - self.t_stop >= self.min_stop and self.stop:
            import statistics
            self.samples.append((0.5 * (self.t_stop + t), statistics.median(self.stop), core.turned))
            self._fit(t, core)
        self.t_stop = None

    def _fit(self, t, core):
        if len(self.samples) < self.min_samples or self.samples[-1][0] - self.samples[0][0] < self.min_span:
            return
        import numpy as np
        S = np.array(self.samples)
        self.samples = []
        tt, th, tu = S[:, 0] - S[0, 0], S[:, 1], S[:, 2] - S[0, 2]
        use_scale = np.ptp(tu) > self.min_turn and abs(np.corrcoef(tt, tu)[0, 1]) < 0.95
        A = np.c_[np.ones_like(tt), tt, tu] if use_scale else np.c_[np.ones_like(tt), tt]
        coef, *_ = np.linalg.lstsq(A, th, rcond=None)
        e = -coef[1]
        s = -coef[2] if use_scale else 0.0
        core.bias += float(np.clip(self.k * e / core.gain, -self.max_db, self.max_db))
        core.gain /= (1.0 + float(np.clip(self.k * s, -self.max_ds, self.max_ds)))
        self.log.append((t, core.bias, core.gain, e, s))


def read_bag(path):
    """(kind, t, values) records from a recording: imu (wz), odom (x, y, yaw, v, w), m2o (yaw of map->odom)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path), rosbag2_py.ConverterOptions('', ''))
    out = []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/imu':
            m = deserialize_message(data, Imu)
            out.append(('imu', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z))
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            p = m.pose.pose
            out.append(('odom', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        (p.position.x, p.position.y, quat_yaw(p.orientation), m.twist.twist.linear.x,
                         m.twist.twist.angular.z)))
        elif topic == '/odom_imu':                  # live A-1/A-2 runs: the odom frame AMCL worked in
            m = deserialize_message(data, Odometry)
            out.append(('odom_imu', m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
                        quat_yaw(m.pose.pose.orientation)))
        elif topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    out.append(('m2o', tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9,
                                quat_yaw(tr.transform.rotation)))
    return out


def simulate(recs, inject_bias=0.0, inject_scale=0.0, a2=False, amcl_hz=2.0, amcl_noise_deg=0.5, seed=0,
             bias_time=2.0):
    """Replay a recording through ImuOdom (optionally with a worse gyro and the A-2 corrector).
    The reference heading is Cartographer's (map->odom yaw in the bag + wheel yaw). For A-2 it is fed like AMCL:
    `amcl_hz` samples with `amcl_noise_deg` noise. Returns (t, odom heading error vs reference [rad], corrector)."""
    import numpy as np
    rng = np.random.default_rng(seed)
    core = ImuOdom(bias_time=bias_time)
    corr = DriftCorrector() if a2 else None
    core.ema_bias = not a2
    m2o, t_amcl = None, -1e9
    # reference heading = map->odom yaw + the yaw of the odom frame that was live when recorded: wheel odometry
    # (Cartographer recordings) or /odom_imu (recordings made with imu_odom.py publishing the TF)
    live_imu = any(k == 'odom_imu' for k, _, _ in recs)
    oi = None
    T, E = [], []
    t_start = recs[0][1]
    for kind, t, v in recs:
        if kind == 'imu':
            # the extra bias appears 10 s after the start (after the standing-still bias measurement), like a
            # gyro warming up; the scale error is there from the start
            core.imu(t, (1.0 + inject_scale) * v + (inject_bias if t - t_start > 10.0 else 0.0))
        elif kind == 'm2o':
            m2o = v
        elif kind == 'odom_imu':
            oi = v
        elif kind == 'odom' and core.wheel_step(t, *v) and m2o is not None and (oi is not None or not live_imu):
            ref = wrap(m2o + (oi if live_imu else v[2]))        # map heading of the robot (Cartographer or AMCL)
            err = wrap(core.pose()[2] - ref)
            T.append(t)
            E.append(err)
            if corr is not None and t - t_amcl >= 1.0 / amcl_hz:
                t_amcl = t
                theta = wrap(ref - core.pose()[2] + math.radians(rng.normal(0, amcl_noise_deg)))
                corr.add(t, theta, core)
    T = np.array(T)
    E = np.unwrap(np.array(E))
    return T - T[0], E - E[0], corr, core          # error relative to the start (the bag may start mid-mapping)


def run_a2_test(a):
    import numpy as np
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    bags = a.bag.split(',')
    fig, axes = plt.subplots(len(bags), 1, figsize=(11, 3.8 * len(bags)), squeeze=False)
    for ax, bag in zip(axes[:, 0], bags):
        recs = read_bag(bag)
        name = bag.rstrip('/').split('/')[-1]
        cases = [('A-1, gyro as is', 0, 0, False, 'tab:orange', '-'),
                 ('A-2, gyro as is', 0, 0, True, 'tab:green', '-'),
                 (f'A-1, worse gyro (bias {a.inject_bias:+.3f} rad/s, scale {a.inject_scale:+.0%})',
                  a.inject_bias, a.inject_scale, False, 'tab:red', '--'),
                 ('A-2, same worse gyro', a.inject_bias, a.inject_scale, True, 'tab:blue', '--')]
        print(f'== {name}')
        for label, ib, isc, use, c, ls in cases:
            t, e, corr, core = simulate(recs, ib, isc, use, bias_time=a.bias_time)
            d = np.degrees(e)
            last = d[t > t[-1] - 30] if t[-1] > 60 else d
            print(f'  {label:62s} RMS {np.sqrt(np.mean(d ** 2)):5.1f}  worst {d[np.argmax(np.abs(d))]:+6.1f}  '
                  f'last 30 s RMS {np.sqrt(np.mean(last ** 2)):5.1f} deg'
                  + (f'   bias {core.bias:+.4f} rad/s, gain {core.gain:.4f} ({len(corr.log)} updates)' if use else ''))
            ax.plot(t, d, ls, color=c, lw=1.2, label=label)
        ax.axhline(0, color='k', lw=0.6)
        ax.set_ylabel('odom heading error [deg]')
        ax.set_title(f'{name}: odom heading - map heading (A-2 fed at 2 Hz, +0.5 deg noise)', fontsize=10)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    axes[-1, 0].set_xlabel('time [s]')
    fig.tight_layout()
    fig.savefig(a.plot or 'a2_test.png', dpi=100)
    print(f'picture: {a.plot or "a2_test.png"}')


def run_bag(a):
    """Offline: integrate a recording and compare wheel / IMU heading with Cartographer's (map->odom in the bag)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag), rosbag2_py.ConverterOptions('', ''))
    core = ImuOdom(bias_time=a.bias_time)
    m2o = None
    rows = []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/imu':
            m = deserialize_message(data, Imu)
            core.imu(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angular_velocity.z)
        elif topic == '/odom':
            m = deserialize_message(data, Odometry)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = m.pose.pose
            wyaw = quat_yaw(p.orientation)
            if core.wheel_step(t, p.position.x, p.position.y, wyaw, m.twist.twist.linear.x, m.twist.twist.angular.z) \
                    and m2o is not None:
                ox, oy, oyaw = m2o
                carto = wrap(oyaw + wyaw)                         # Cartographer heading of the robot
                rows.append((t, wyaw, core.pose()[2], carto))
        elif topic == '/tf':
            for tr in deserialize_message(data, TFMessage).transforms:
                if tr.header.frame_id == 'map' and tr.child_frame_id == 'odom':
                    q = tr.transform.rotation
                    m2o = (tr.transform.translation.x, tr.transform.translation.y, quat_yaw(q))
    if not rows:
        sys.exit('no map->odom in the bag to compare with')
    import numpy as np
    R = np.array(rows)
    t0 = R[0, 0]
    # headings relative to the first sample, unwrapped
    wheel = np.unwrap(R[:, 1]) - np.unwrap(R[:, 1])[0]
    imu = np.unwrap(R[:, 2]) - np.unwrap(R[:, 2])[0]
    carto = np.unwrap(R[:, 3]) - np.unwrap(R[:, 3])[0]
    ew, ei = np.degrees(wheel - carto), np.degrees(imu - carto)
    print(f'gyro bias {core.bias:+.5f} rad/s; {len(R)} samples over {R[-1, 0] - t0:.0f} s; total turn '
          f'{np.degrees(carto[-1]):+.0f} deg (Cartographer), {np.degrees(np.abs(np.diff(carto)).sum()):.0f} deg turned')
    print(f'heading error vs Cartographer [deg]   wheel odom: end {ew[-1]:+.1f}, worst {ew[np.argmax(np.abs(ew))]:+.1f}'
          f'   IMU odom: end {ei[-1]:+.1f}, worst {ei[np.argmax(np.abs(ei))]:+.1f}')
    if a.plot:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
        ax[0].plot(R[:, 0] - t0, np.degrees(carto), 'k', label='Cartographer (scan matched)')
        ax[0].plot(R[:, 0] - t0, np.degrees(wheel), label='wheel odometry')
        ax[0].plot(R[:, 0] - t0, np.degrees(imu), label='IMU odometry (A-1)')
        ax[0].set_ylabel('heading [deg]')
        ax[0].legend()
        ax[1].plot(R[:, 0] - t0, ew, label='wheel - Cartographer')
        ax[1].plot(R[:, 0] - t0, ei, label='IMU - Cartographer')
        ax[1].axhline(0, color='k', lw=0.6)
        ax[1].set_ylabel('heading error [deg]')
        ax[1].set_xlabel('time [s]')
        ax[1].legend()
        for x in ax:
            x.grid(alpha=0.3)
        fig.suptitle(f'heading: wheel vs IMU odometry, {a.bag.rstrip("/").split("/")[-1]}')
        fig.tight_layout()
        fig.savefig(a.plot, dpi=100)
        print(f'picture: {a.plot}')


def run_ros(a):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    from tf2_ros import TransformBroadcaster

    rclpy.init()
    node = Node('imu_odom')
    core = ImuOdom(bias_time=a.bias_time, gain=a.gain)
    pub = node.create_publisher(Odometry, '/odom_imu', 20)
    tfb = None if a.no_tf else TransformBroadcaster(node)
    state = {'n': 0, 'warned': False}

    def on_imu(m):
        core.imu(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, getattr(m.angular_velocity, a.gyro_axis))

    def on_odom(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        p = m.pose.pose
        ok = core.wheel_step(t, p.position.x, p.position.y, quat_yaw(p.orientation),
                             m.twist.twist.linear.x, m.twist.twist.angular.z)
        if not ok:
            if not state['warned'] and core.wheel is not None and core.bias is None:
                node.get_logger().info(f'measuring gyro bias ({a.bias_time:.0f} s): keep the robot still')
                state['warned'] = True
            if not a.publish_before_ready:
                return
        x, y, yaw = core.pose()
        qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)
        o = Odometry()
        o.header = m.header
        o.header.frame_id = a.odom_frame
        o.child_frame_id = a.base_frame
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        o.pose.covariance = m.pose.covariance
        o.twist.twist.linear.x = m.twist.twist.linear.x
        o.twist.twist.angular.z = core.wz
        o.twist.covariance = m.twist.covariance
        pub.publish(o)
        if tfb is not None:
            tr = TransformStamped()
            tr.header = o.header
            tr.child_frame_id = a.base_frame
            tr.transform.translation.x, tr.transform.translation.y = x, y
            tr.transform.rotation.z, tr.transform.rotation.w = qz, qw
            tfb.sendTransform(tr)
        state['n'] += 1
        if state['n'] == 1:
            node.get_logger().info(f'running: gyro bias {core.bias:+.5f} rad/s; TF {"off" if a.no_tf else a.odom_frame + " -> " + a.base_frame}')

    node.create_subscription(Imu, a.imu_topic, on_imu, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/odom', on_odom, 50)

    def status():
        if core.ready():
            x, y, yaw = core.pose()
            wx, wy, wyaw = core.wheel
            node.get_logger().info(f'IMU odom ({x:+.3f}, {y:+.3f}, {math.degrees(yaw):+.1f} deg)  wheel ({wx:+.3f}, '
                                   f'{wy:+.3f}, {math.degrees(wyaw):+.1f} deg)  heading diff '
                                   f'{math.degrees(wrap(yaw - wyaw)):+.1f} deg  bias {core.bias:+.5f}')
    node.create_timer(5.0, status)

    if a.yawcomp != 'off':
        # A-2 (flow chart Yaw compensation): psi = psi_gyro + delta, delta from the lidar walls or from AMCL
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        yc = YawComp(core, ref=a.yawcomp, gain=a.yc_gain, max_jump=math.radians(a.yc_max_jump),
                     max_rate=a.yc_max_rate, deskew=a.yc_deskew)
        if a.yawcomp == 'lidar':
            node.create_subscription(LaserScan, a.scan_topic, lambda m: yc.scan(
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.ranges, m.angle_min, m.angle_increment,
                m.range_min, m.range_max, m.time_increment), qos_profile_sensor_data)
        else:
            node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: yc.amcl(
                m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, quat_yaw(m.pose.pose.orientation)), 10)

        def yc_status():
            if yc.delta is not None:
                node.get_logger().info(f'yaw compensation ({a.yawcomp}): delta {math.degrees(yc.delta):+.2f} deg, '
                                       f'used {yc.stats["used"]}, dropped jump {yc.stats["jump"]} / '
                                       f'no walls {yc.stats["quality"]}')
        node.create_timer(5.0, yc_status)
        node.get_logger().info(f'A-2 yaw compensation on (reference {a.yawcomp}, gain {a.yc_gain}, '
                               f'max jump {a.yc_max_jump} deg)')

    if a.a2:
        # A-2 live: AMCL's map -> odom yaw (TF) at 2 Hz into the drift corrector (bias / scale of the gyro only)
        from tf2_ros import Buffer, TransformListener
        tfbuf = Buffer()
        TransformListener(tfbuf, node)
        corr = DriftCorrector(k=a.a2_gain)
        core.ema_bias = False
        nlog = {'n': 0}

        def a2_tick():
            if not core.ready():
                return
            try:
                tr = tfbuf.lookup_transform('map', a.odom_frame, rclpy.time.Time())
            except Exception:
                return
            t = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
            corr.add(t, quat_yaw(tr.transform.rotation), core)
            if len(corr.log) > nlog['n']:
                nlog['n'] = len(corr.log)
                _, b, g, e, s = corr.log[-1]
                node.get_logger().info(f'A-2 update {nlog["n"]}: residual bias {e:+.5f} rad/s, scale {s:+.4f} '
                                       f'-> gyro bias {b:+.5f}, gain {g:.4f}')
        node.create_timer(0.5, a2_tick)
        node.get_logger().info('A-2 on: gyro bias/scale corrected from AMCL map->odom yaw measured at stops '
                               '(fit after 5 stops over >= 60 s)')
    if not a.no_tf:
        others = [i.node_name for i in node.get_publishers_info_by_topic('/tf')]
        node.get_logger().info('make sure the Pi runs with odom_tf:=false, else two nodes publish odom -> base_footprint'
                               f' (/tf publishers now: {", ".join(sorted(set(others))) or "none"})')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--imu-topic', default='/imu', help='/imu_raw: patched firmware (robot.launch.py imu_raw:=true)')
    ap.add_argument('--gyro-axis', default='z', choices=['x', 'y', 'z'],
                    help='/imu_raw: z = no deadband, y = no average and no deadband, x = stock')
    ap.add_argument('--no-tf', action='store_true', help='publish /odom_imu only (compare with the wheel TF on)')
    ap.add_argument('--bias-time', type=float, default=2.0, help='s of standing still to measure the gyro bias')
    ap.add_argument('--gain', type=float, default=1.0, help='gyro scale (1 = trust the IMU as measured)')
    ap.add_argument('--odom-frame', default='odom')
    ap.add_argument('--base-frame', default='base_footprint')
    ap.add_argument('--publish-before-ready', action='store_true', help=argparse.SUPPRESS)
    ap.add_argument('--bag', default=None, help='offline: integrate this recording and compare headings')
    ap.add_argument('--plot', default=None, help='with --bag: save a heading plot here')
    ap.add_argument('--yawcomp', default='off', choices=['off', 'lidar', 'amcl'],
                    help='A-2 as in the flow chart: psi = psi_gyro + delta, delta from the lidar walls or AMCL')
    ap.add_argument('--yc-gain', type=float, default=0.1, help='A-2: share of a new delta taken per sample')
    ap.add_argument('--yc-max-jump', type=float, default=5.0, help='A-2: drop delta changes above this [deg]')
    ap.add_argument('--yc-max-rate', type=float, default=0.15, help='lidar: skip scans while turning faster [rad/s]')
    ap.add_argument('--yc-deskew', type=float, default=-1.0,
                    help='lidar: sign of the per-beam rotation correction (-1 LDS-03 on waffle_mpx, 0 off; '
                         'measure it for another LiDAR)')
    ap.add_argument('--scan-topic', default='/scan_filtered')
    ap.add_argument('--a2', action='store_true', help='(old) gyro bias/scale from AMCL map->odom yaw trend')
    ap.add_argument('--a2-gain', type=float, default=0.5, help='A-2: fraction of the fitted error removed per fit')
    ap.add_argument('--a2-test', action='store_true', help='with --bag A[,B]: offline A-2 test (AMCL emulated)')
    ap.add_argument('--inject-bias', type=float, default=0.004, help='a2 test: extra gyro bias [rad/s]')
    ap.add_argument('--inject-scale', type=float, default=0.03, help='a2 test: extra gyro scale error')
    a, _ros_args = ap.parse_known_args()   # --ros-args ... are left to rclpy
    if a.bag and a.a2_test:
        run_a2_test(a)
    elif a.bag:
        run_bag(a)
    else:
        run_ros(a)


if __name__ == '__main__':
    main()
