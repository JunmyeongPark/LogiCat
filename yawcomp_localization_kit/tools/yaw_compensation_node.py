#!/usr/bin/env python3
"""
Yaw compensation 노드  (Localization flow chart 의 앞부분)

    Lidar (/scan) ─┐
                   ├─ ① Time sync ─ ② Lidar yaw ─ ③ Yaw compensation ─(ψ)─┐
    IMU   (/imu)  ─┘                                                       ├─ ⑤ Compensated /odom
      └──(ω)─────┐                                                         │    + TF (odom → base_footprint)
    Encoder(/odom)┴─ ④ Velocity correction ──────────────────(v, ω)───────┘

  ① Time sync          IMU 값을 1.5 s 동안 쌓아 두고, 스캔이 오면 "스캔이 찍힌 시각"의 IMU yaw 를 꺼낸다.
  ② Lidar yaw          미로 벽은 0°/90° 방향 → 스캔에서 벽 방향을 찾으면 로봇 yaw 를 알 수 있다.
  ③ Yaw compensation   Δψ = ψ_lidar(k-1) − ψ_imu(k-1)      (같은 시각의 두 값 차이)
                       ψ(k) = ψ_imu(k) + Δψ                (지금 IMU 값 + 차이)
  ④ Velocity           v = 엔코더 속도,  ω = IMU 자이로
  ⑤ Odometry           x += v·cos ψ·dt,   y += v·sin ψ·dt

사용 전 확인
  * hardware_controller_manager.yaml 에서  enable_odom_tf: false
    (odom → base_footprint TF 는 이 노드만 발행해야 한다)
  * 출발할 때 로봇 방향을 initial_yaw_deg 로 넣는다 (벽 기준 0 / 90 / 180 / 270).

실행
  python3 yaw_compensation_node.py
  python3 yaw_compensation_node.py --ros-args -p initial_yaw_deg:=0.0
"""
import math
from bisect import bisect_left
from collections import deque

import numpy as np


# =============================================================================
#  설정값  (여기 숫자만 바꾸면 동작이 바뀐다)
# =============================================================================
IMU_BUFFER_SEC = 1.5        # ① IMU 값을 몇 초 동안 보관할지 (라이다 지연 0.1~0.2 s 보다 충분히 길게)

GAIN = 0.1                  # ③ 새 Δψ 를 얼마나 반영할지 (0.1 = 10 %씩 천천히 따라감)
MAX_JUMP_DEG = 5.0          # ③ 이보다 크게 튀는 Δψ 는 버린다 [deg]
MIN_QUALITY = 0.35          # ② 벽이 이 정도 이상 뚜렷하게 보일 때만 사용 (0~1)

SCAN_MAX_RANGE = 3.5        # ② 이보다 먼 점은 사용 안 함 [m]  (미로 대각선 ≈ 3 m)
SCAN_MIN_RANGE = 0.05       # ② 이보다 가까운 점은 사용 안 함 [m]
SEGMENT_MIN = 0.02          # ② 벽 조각 길이 범위 [m]
SEGMENT_MAX = 0.15
WALL_TOLERANCE_DEG = 8.0    # ② 0°/90° 에서 이 각도 이내인 조각만 벽으로 인정 [deg]


# =============================================================================
#  각도 도우미
# =============================================================================
def wrap(angle):
    """각도를 -180° ~ +180° (라디안) 범위로 맞춘다."""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def quat_to_yaw(q):
    """쿼터니언 → yaw [rad]"""
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


# =============================================================================
#  ② Lidar 로 yaw 구하기
# =============================================================================
def wall_angle(ranges, angle_min, angle_increment, range_min, range_max, rotation_per_beam=0.0):
    """스캔에서 벽이 로봇 기준 몇 도 기울어져 보이는지 구한다.

    방법
      1. 스캔 점들을 (x, y) 로 바꾼다.
      2. 이웃한 점끼리 이어 짧은 "벽 조각"을 만들고, 각 조각의 각도를 구한다. 
           -> 벽의 샘플링을 많이 만들고 평균을 구해 정확한 로봇과 벽과의 방향을 구함
      3. 미로 벽은 0°/90°/180°/270° 뿐이므로, 각도를 4배 하면 모두 같은 방향이 된다.
         → 평균을 내고 4로 나누면 벽 방향 (−45° ~ +45°).
      4. 그 방향에서 많이 벗어난 조각(모서리, 쓰레기, 잡음)을 빼고 다시 평균.

    rotation_per_beam: 스캔 한 바퀴 동안 로봇이 돈 만큼 각 점의 각도를 보정 (회전 중 왜곡 제거)

    반환: (벽 각도 [rad] 또는 None, 품질 0~1)
    """
    r = np.asarray(ranges, dtype=float)
    beam = np.arange(r.size)

    # 1. 쓸 수 있는 점만 골라 (x, y) 로 변환
    valid = (np.isfinite(r)
             & (r > max(range_min, SCAN_MIN_RANGE))
             & (r < min(range_max, SCAN_MAX_RANGE)))
    angle = angle_min + beam * angle_increment + beam * rotation_per_beam
    x = r * np.cos(angle)
    y = r * np.sin(angle)

    # 2. 점 i-2 와 i+2 를 이어 벽 조각 만들기 (가운데 점 i 도 유효해야 함)
    start, end = beam[:-4], beam[4:]
    use = valid[start] & valid[end] & valid[start + 2]
    with np.errstate(invalid='ignore'):
        dx = x[end] - x[start]
        dy = y[end] - y[start]
    length = np.hypot(dx, dy)
    use &= (length > SEGMENT_MIN) & (length < SEGMENT_MAX)
    if use.sum() < 20:
        return None, 0.0                       # 벽이 거의 안 보임
    seg_angle = np.arctan2(dy[use], dx[use])

    # 3. 각도 x4 → 평균 → /4  =  벽 방향
    cos4 = np.cos(4 * seg_angle)
    sin4 = np.sin(4 * seg_angle)
    wall = math.atan2(sin4.sum(), cos4.sum()) / 4

    # 4. 벽 방향에서 벗어난 조각 제거 후 다시 평균
    off = np.abs(wrap_array(4 * (seg_angle - wall))) / 4
    on_wall = off < math.radians(WALL_TOLERANCE_DEG)
    if on_wall.sum() < 15:
        return None, 0.0
    wall = math.atan2(sin4[on_wall].sum(), cos4[on_wall].sum()) / 4

    quality = math.hypot(cos4.sum(), sin4.sum()) / seg_angle.size   # 1 이면 모든 조각이 벽과 평행
    return wall, quality


def wrap_array(angle):
    """wrap() 의 numpy 배열 버전"""
    return (angle + math.pi) % (2 * math.pi) - math.pi


def lidar_yaw(wall, yaw_guess):
    """벽 각도 → 로봇 yaw.

    벽이 로봇 기준 +10° 로 보이면, 로봇은 −10° (또는 80°, 170°, −100°) 를 보고 있다.
    이 4개 중 현재 추정값(yaw_guess)에 가장 가까운 것을 고른다.
    """
    candidate = -wall
    n = round((yaw_guess - candidate) / (math.pi / 2))
    return wrap(candidate + n * math.pi / 2)


# =============================================================================
#  ① + ③  Time sync 와 Yaw compensation   (ROS 없이 동작 → 오프라인 테스트 가능)
# =============================================================================
class YawCompensator:

    def __init__(self, initial_yaw=0.0, gain=GAIN, max_jump=math.radians(MAX_JUMP_DEG),
                 buffer_s=IMU_BUFFER_SEC, min_quality=MIN_QUALITY):
        self.initial_yaw = initial_yaw
        self.gain = gain
        self.max_jump = max_jump
        self.buffer_s = buffer_s
        self.min_quality = min_quality

        # ① IMU 버퍼 (시각, yaw, ω)
        self.imu_time = deque()
        self.imu_yaw = deque()       # 연속값 (±180° 에서 끊기지 않게 펼친 값)
        self.imu_omega = deque()

        # ③ Δψ = ψ_lidar − ψ_imu
        self.delta = None

        # 상태 확인용 카운터
        self.stats = dict(scans=0, used=0, rejected_jump=0, rejected_quality=0, no_imu=0)

    # ---------- ① IMU 받기 -------------------------------------------------
    def add_imu(self, t, yaw, omega):
        if self.imu_time:
            if t <= self.imu_time[-1]:
                return                                           # 순서가 꼬인 값은 무시
            yaw = self.imu_yaw[-1] + wrap(yaw - self.imu_yaw[-1])  # ±180° 경계 펼치기

        self.imu_time.append(t)
        self.imu_yaw.append(yaw)
        self.imu_omega.append(omega)

        # 오래된 값 버리기
        while self.imu_time[0] < t - self.buffer_s:
            self.imu_time.popleft()
            self.imu_yaw.popleft()
            self.imu_omega.popleft()

        # 첫 IMU 값: 출발 방향이 initial_yaw 가 되도록 Δψ 초기화
        if self.delta is None:
            self.delta = wrap(self.initial_yaw - yaw)

    def imu_at(self, t):
        """시각 t 의 IMU (yaw, ω). 앞뒤 두 값을 직선으로 보간. 버퍼 밖이면 None."""
        times = self.imu_time
        if len(times) < 2 or not (times[0] <= t <= times[-1]):
            return None
        k = max(bisect_left(times, t), 1)
        t0, t1 = times[k - 1], times[k]
        w = 0.0 if t1 == t0 else (t - t0) / (t1 - t0)
        yaw = self.imu_yaw[k - 1] + w * (self.imu_yaw[k] - self.imu_yaw[k - 1])
        omega = self.imu_omega[k - 1] + w * (self.imu_omega[k] - self.imu_omega[k - 1])
        return yaw, omega

    # ---------- ① + ② + ③ 스캔 받기 ------------------------------------------
    def add_scan(self, scan_time, ranges, angle_min, angle_increment,
                 range_min, range_max, time_increment=0.0):
        self.stats['scans'] += 1

        # ① Time sync: 스캔 시각의 IMU 값  →  ψ_imu(k-1)
        imu = self.imu_at(scan_time)
        if imu is None or self.delta is None:
            self.stats['no_imu'] += 1
            return None
        yaw_imu, omega = imu

        # ② Lidar yaw  →  ψ_lidar(k-1)
        wall, quality = wall_angle(ranges, angle_min, angle_increment, range_min, range_max,
                                   rotation_per_beam=omega * time_increment)
        if wall is None or quality < self.min_quality:
            self.stats['rejected_quality'] += 1
            return None
        yaw_guess = wrap(yaw_imu + self.delta)
        yaw_lidar = lidar_yaw(wall, yaw_guess)

        # ③ Δψ = ψ_lidar(k-1) − ψ_imu(k-1)
        new_delta = wrap(yaw_lidar - yaw_imu)
        change = wrap(new_delta - self.delta)
        if abs(change) > self.max_jump:
            self.stats['rejected_jump'] += 1                     # 너무 튀면 버림
            return None
        self.delta = wrap(self.delta + self.gain * change)        # 천천히 반영
        self.stats['used'] += 1
        return yaw_lidar

    # ---------- ③ 보정된 yaw:  ψ(k) = ψ_imu(k) + Δψ ---------------------------
    def yaw_now(self):
        if not self.imu_yaw or self.delta is None:
            return None
        return wrap(self.imu_yaw[-1] + self.delta)

    def yaw_at(self, t):
        imu = self.imu_at(t)
        if imu is None or self.delta is None:
            return self.yaw_now()
        return wrap(imu[0] + self.delta)

    def omega_now(self):
        return self.imu_omega[-1] if self.imu_omega else 0.0


# =============================================================================
#  ⑤ Compensated odometry   (v: 엔코더, ψ: 보정된 yaw)
# =============================================================================
class OdomIntegrator:

    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.last_time = None
        self.last_yaw = None

    def step(self, t, v, yaw):
        """x += v·cos ψ·dt,  y += v·sin ψ·dt   (ψ 는 직전 값과의 중간값 사용)"""
        if self.last_time is not None and t > self.last_time:
            dt = t - self.last_time
            mid_yaw = self.last_yaw + 0.5 * wrap(yaw - self.last_yaw)
            self.x += v * math.cos(mid_yaw) * dt
            self.y += v * math.sin(mid_yaw) * dt
        self.last_time = t
        self.last_yaw = yaw
        return self.x, self.y


# =============================================================================
#  ROS 2 노드
# =============================================================================
def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TransformStamped
    from tf2_ros import TransformBroadcaster

    def to_sec(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    class YawCompensationNode(Node):

        def __init__(self):
            super().__init__('yaw_compensation')

            # 파라미터 (--ros-args -p 이름:=값 으로 변경 가능)
            param = lambda name, default: self.declare_parameter(name, default).value
            imu_topic = param('imu_topic', '/imu')
            scan_topic = param('scan_topic', '/scan')
            odom_in = param('odom_in_topic', '/odom')
            odom_out = param('odom_out_topic', '/odom_compensated')
            self.odom_frame = param('odom_frame', 'odom')
            self.base_frame = param('base_frame', 'base_footprint')
            publish_tf = param('publish_tf', True)
            self.scan_time_offset = param('scan_time_offset', 0.0)   # 라이다·IMU 시계 차이 [s]

            self.compensator = YawCompensator(
                initial_yaw=math.radians(param('initial_yaw_deg', 0.0)),
                gain=param('gain', GAIN),
                max_jump=math.radians(param('max_jump_deg', MAX_JUMP_DEG)),
                buffer_s=param('imu_buffer_s', IMU_BUFFER_SEC),
                min_quality=param('min_quality', MIN_QUALITY))
            self.odometry = OdomIntegrator()

            # 입력 3개
            self.create_subscription(Imu, imu_topic, self.on_imu, qos_profile_sensor_data)
            self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, odom_in, self.on_encoder, 20)

            # 출력: /odom_compensated + TF
            self.odom_pub = self.create_publisher(Odometry, odom_out, 20)
            self.tf_pub = TransformBroadcaster(self) if publish_tf else None

            self.create_timer(5.0, self.print_status)
            self.get_logger().info(
                f'입력 {imu_topic}, {scan_topic}, {odom_in}  →  출력 {odom_out}'
                + (f' + TF {self.odom_frame}→{self.base_frame}' if publish_tf else ''))

        # ① IMU
        def on_imu(self, msg):
            self.compensator.add_imu(to_sec(msg.header),
                                     quat_to_yaw(msg.orientation),
                                     msg.angular_velocity.z)

        # ①②③ Lidar
        def on_scan(self, msg):
            self.compensator.add_scan(to_sec(msg.header) + self.scan_time_offset,
                                      msg.ranges, msg.angle_min, msg.angle_increment,
                                      msg.range_min, msg.range_max, msg.time_increment)

        # ④⑤ Encoder → 보정된 odom 발행
        def on_encoder(self, msg):
            t = to_sec(msg.header)
            yaw = self.compensator.yaw_at(t)             # ③ 보정된 ψ
            if yaw is None:
                return
            v = msg.twist.twist.linear.x                 # ④ v = 엔코더
            omega = self.compensator.omega_now()         # ④ ω = IMU 자이로
            x, y = self.odometry.step(t, v, yaw)         # ⑤ 위치 누적
            self.publish(msg, x, y, yaw, v, omega)

        def publish(self, encoder_msg, x, y, yaw, v, omega):
            qz, qw = math.sin(yaw / 2), math.cos(yaw / 2)

            odom = Odometry()
            odom.header.stamp = encoder_msg.header.stamp
            odom.header.frame_id = self.odom_frame
            odom.child_frame_id = self.base_frame
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = v
            odom.twist.twist.angular.z = omega
            odom.pose.covariance = encoder_msg.pose.covariance
            odom.twist.covariance = encoder_msg.twist.covariance
            self.odom_pub.publish(odom)

            if self.tf_pub:
                tf = TransformStamped()
                tf.header = odom.header
                tf.child_frame_id = self.base_frame
                tf.transform.translation.x = x
                tf.transform.translation.y = y
                tf.transform.rotation.z = qz
                tf.transform.rotation.w = qw
                self.tf_pub.sendTransform(tf)

        # 5초마다 상태 출력
        def print_status(self):
            c = self.compensator
            yaw = c.yaw_now()
            if yaw is None:
                self.get_logger().warning('/imu 기다리는 중 ...')
                return
            s = c.stats
            self.get_logger().info(
                f'yaw {math.degrees(yaw):7.2f}°  Δψ {math.degrees(c.delta):6.2f}°  |  '
                f'스캔 {s["scans"]} (사용 {s["used"]}, 튐 {s["rejected_jump"]}, '
                f'벽 안보임 {s["rejected_quality"]}, IMU 없음 {s["no_imu"]})  |  '
                f'x {self.odometry.x:.3f}  y {self.odometry.y:.3f}')

    rclpy.init()
    node = YawCompensationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
