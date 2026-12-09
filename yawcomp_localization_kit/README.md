# 경로 추종 제어기 + yaw_compensation 위치 추정 (TurtleBot3 Waffle Pi + OpenMANIPULATOR-X)

2026-12-03~04 실험에서 정한 **경로 추종 제어기**와 **위치 추정** 설정입니다. 로봇의 라즈베리파이에서 실행합니다.

| 구성 | 최종 설정 | 실험 결과 (실험한 로봇, 경로 4개 왕복 10구간) |
|---|---|---|
| 횡제어기 | Pure Pursuit, 앞보기 거리 L_d 0.12 m | 경로 횡오차 RMSE 0.81 cm / 최대 2.23 cm |
| 종제어기 | 목표 0.20 m/s, 끝에서 감속, 바퀴 한계 0.23 m/s | |
| odom | 이동 거리 = 바퀴 엔코더, 회전 = IMU 자이로 | |
| 방향 보정 | **yaw_compensation**: ψ = ψ_imu + Δψ, Δψ = ψ_ref − ψ_imu (ψ_ref = LiDAR로 본 벽 방향) | odom 방향 평균 오차 5.4° → 1.8°, 드리프트 0.91 → 0.03 °/분 |
| AMCL | 4 Hz 고정 갱신 (서 있을 때도 갱신) | |

---

## 1. 폴더 구성

```
yawcomp_localization_kit/
├── run.sh                          위치 추정 실행 (check / localize / odom-tf-off)
├── config/
│   ├── robot.env                   로봇마다 바꾸는 설정
│   └── localization.yaml           AMCL / 지도 서버 / collision_monitor 파라미터
├── launch/localization.launch.py   위치 추정 노드를 한 번에 실행
├── scripts/odom_tf_off.sh          바퀴 컨트롤러의 odom TF를 실행 중에 끄기
├── tools/
│   ├── pp_controller.py            ★ 종·횡제어기 (Pure Pursuit + 속도 프로파일)
│   ├── imu_odom.py                 ★ 자이로 회전 odom + yaw_compensation
│   ├── yaw_compensation_node.py    스캔에서 벽 방향 구하기 (imu_odom이 불러 씀)
│   ├── scan_self_filter.py         로봇 몸에 맞은 LiDAR 점 제거
│   └── scan_throttle.py            AMCL 4 Hz용 스캔
└── COLCON_IGNORE                   colcon 빌드에서 이 폴더를 건너뜀
```

빌드는 필요 없습니다. Python과 launch 파일을 그대로 실행합니다.

---

## 2. 제어기: `tools/pp_controller.py`

ROS 없이 계산만 하는 라이브러리입니다 (numpy만 사용). 경로와 로봇 위치를 넣으면 속도 명령 (v, ω)을 돌려줍니다. **이 파일만으로 로봇이 움직이지는 않습니다.** 플래너 경로를 받아 `/cmd_vel`로 내보내는 부분은 쓰는 쪽에서 붙여야 합니다.

```python
from pp_controller import PurePursuit, PPParams

pp = PurePursuit(path_xy, PPParams())      # path_xy: (N, 2) 지도 좌표, 1 cm 간격
while not pp.done:
    x, y, yaw = 지금_로봇_위치()             # map -> base_footprint
    v, w = pp.step(x, y, yaw)               # m/s, rad/s
    cmd_vel_보내기(v, w)
```

**경로는 1 cm 간격으로 넣어야 합니다.** 곡률 계산과 남은 거리를 점 간격 1 cm(`STEP = 0.01`)로 가정합니다. 플래너 경로(지도 칸 간격, 수 cm)는 먼저 1 cm 간격으로 다시 나눕니다.

### 매 제어 주기마다 하는 일

1. 경로에서 로봇에 가장 가까운 점을 찾습니다. 앞으로만 찾으므로 S자나 고리 경로에서도 되돌아가지 않습니다.
2. 가까운 점부터 L_d 이상 떨어진 첫 점을 목표점(carrot)으로 잡습니다.
3. α = 로봇 방향에서 목표점까지의 각도. 곡률 k = 2 sin α / d, ω = v·k.
4. 출발 때 |α| > 45°면 먼저 제자리 회전합니다 (8° 안에 들어오면 출발).
5. 경로 끝 0.40 m 전부터 속도를 줄이고, 끝에서 3 cm 안에 들어오면 `done`이 됩니다.
6. 바깥 바퀴 속도가 0.23 m/s를 넘으면 v와 ω를 같은 비율로 줄입니다 (그리는 원호는 유지).

### 파라미터 (`PPParams`)

| 이름 | 값 | 뜻 |
|---|---|---|
| `ld` | 0.12 m | 앞보기 거리. 0.08~0.30을 시험해서 정함 |
| `v` | 0.20 m/s | 목표 속도 |
| `wheel_max` | 0.23 m/s | 바퀴 하나의 최대 속도 (11 V에서 측정). 0이면 끔 |
| `w_max` | 1.5 rad/s | 최대 회전 속도 (실측) |
| `approach` / `v_min` | 0.40 m / 0.05 m/s | 끝에서 감속을 시작하는 거리 / 최저 속도 |
| `rotate_angle` / `rotate_done` / `rotate_w` | 45° / 8° / 0.8 rad/s | 출발 제자리 회전 |
| `goal_tol` | 0.03 m | 도착 판정 |
| `mode` | `fixed` | `curv`로 바꾸면 곡률에 따라 L_d를 `ld_min`~`ld_max`(0.10~0.15)로 바꿈 (시험했지만 채택 안 함) |

### 알아 둘 점

- 도착 때 **방향은 맞추지 않습니다.** 위치(3 cm)만 봅니다.
- 종제어는 속도 프로파일(목표 속도, 감속, 바퀴 한계)뿐이고, 실제 속도를 되먹이는 루프는 없습니다. 식별한 동역학(지연 63 ms, 시정수 40 ms, 정상상태 이득 0.99)에서는 명령대로 거의 나와서 이것으로 충분했습니다.

---

## 3. 위치 추정

### 3-1. 구성

```
OpenCR ──/odom (바퀴, 50 Hz)──────────────┐
       ──/imu (자이로, 50 Hz)──────────────┤
                                           ▼
LiDAR ──/scan──► scan_self_filter ──/scan_filtered──► imu_odom.py ──TF odom→base_footprint, /odom_imu
                         │                 (벽 방향 = ψ_ref, 10 Hz)   ψ = ψ_imu + Δψ
                         ▼
                   scan_throttle (4 Hz) ──/scan_amcl──► AMCL ──TF map→odom
                                                   지도 서버 ──/map
               collision_monitor: /cmd_vel_smoothed ──► /cmd_vel (부딪히기 1.2초 전부터 감속)
```

| 노드 | 하는 일 |
|---|---|
| `scan_self_filter.py` | LiDAR 점 중 로봇 몸(`FOOTPRINT` 상자) 안에 떨어지는 점을 지움 |
| `imu_odom.py` | 바퀴로 이동 거리, 자이로로 회전을 계산해 odom → base_footprint를 냄. 처음 2초 동안 서 있는 자이로 값으로 영점을 잡음 |
| yaw_compensation (`imu_odom.py` 안) | 스캔으로 본 벽 방향(ψ_ref)과 **같은 시각의** 자이로 방향(ψ_imu, 앞뒤 샘플 보간)의 차이 Δψ를 10 %씩 반영. 5° 넘게 튀는 값과, 0.15 rad/s보다 빨리 도는 동안의 스캔은 버림 |
| `scan_throttle.py` + AMCL | AMCL이 움직임과 상관없이 4 Hz로 갱신 |
| collision_monitor | 제어기 명령(`/cmd_vel_smoothed`)을 받아 충돌이 1.2초 안이면 줄여서 `/cmd_vel`로 냄 |

- **바퀴 odom TF는 꺼야 합니다.** base_footprint의 부모(odom)는 하나여야 하는데, imu_odom이 그 TF를 냅니다. `run.sh`가 실행 중인 바퀴 컨트롤러에서 자동으로 끕니다(`scripts/odom_tf_off.sh`: 컨트롤러를 잠깐 내렸다 올림, 바퀴가 약 1초 멈춤). `/odom` 토픽은 계속 나옵니다.
- **벽 방향을 기준으로 쓰므로** 경기장 벽이 서로 직각(0°/90°)이어야 합니다. 실험한 방은 0.8° 안에서 직각이었습니다.
- Python 노드는 `nice 10`으로 실행해서 Pi에서 ros2_control 루프를 방해하지 않게 했습니다.

### 3-2. 준비 (처음 한 번, [Pi])

필요한 패키지:
```bash
sudo apt install ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-nav2-amcl ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-nav2-collision-monitor ros-$ROS_DISTRO-nav2-lifecycle-manager python3-numpy python3-yaml
```

내 로봇 설정 파일 만들기:
```bash
cd ~/LogiCat/yawcomp_localization_kit && cp config/robot.env config/my_robot.env
```

`config/my_robot.env`에서 바꾸는 값:

| 값 | 기본값 | 설명 |
|---|---|---|
| `MAP` | (비어 있음) | **꼭 넣기.** 경기장 지도 YAML 경로 |
| `START_X/Y/YAW` | 0 0 0 | 시작할 때 로봇이 지도 위 어디에 있는지 (AMCL 초기 위치). SLAM을 출발 자리에서 시작했다면 0 0 0 |
| `WS_SETUP` | (비어 있음) | 로봇 워크스페이스 `setup.bash`를 자동으로 source하려면 |
| `SCAN_TOPIC` / `IMU_TOPIC` | `/scan` / `/imu` | 토픽 이름이 다르면 |
| `FOOTPRINT` | Waffle + 팔 상자 | 로봇 모양이 다르면 |
| `YC_DESKEW` | 0 | 도는 동안 스캔 휨 보정. 실험한 LDS-03은 −1로 측정했음. 팀 coin_d4는 측정 전이라 0(끔) |
| `ODOM_TF_OFF` | auto | 바퀴 odom TF를 자동으로 끌지. 로봇을 이미 TF 꺼진 상태로 켰다면 no |

### 3-3. 실행 ([Pi])

1. 로봇을 켭니다 (각자 쓰는 bringup).
2. 점검 (아무것도 바꾸지 않음):
```bash
./run.sh -c config/my_robot.env check
```
3. 로봇을 시작 위치에 두고 위치 추정을 켭니다. **처음 3초 로봇을 건드리지 않습니다** (자이로 영점).
```bash
./run.sh -c config/my_robot.env localize
```
4. AMCL 위치가 어긋나 있으면 [노트북] RViz의 **2D Pose Estimate**로 맞춥니다 (같은 `ROS_DOMAIN_ID`, Fixed Frame `map`).

Ctrl+C로 끕니다. 끈 뒤에도 바퀴 odom TF는 꺼진 채로 있으므로, 원래대로 쓰려면 로봇 bringup을 다시 켭니다.

### 3-4. 나오는 것

| 토픽 / TF | 내용 |
|---|---|
| TF `map → odom` | AMCL |
| TF `odom → base_footprint`, `/odom_imu` | imu_odom (50 Hz) |
| `/amcl_pose` | AMCL 위치 |
| `/scan_filtered` | 몸 점을 지운 스캔 |
| `/cmd_vel_smoothed` → `/cmd_vel` | 제어기는 `/cmd_vel_smoothed`로 보내면 collision_monitor를 거쳐 로봇에 감 |

---

## 4. 문제 해결

| 증상 | 원인 | 해결 |
|---|---|---|
| `set MAP in ...` | 설정 파일에 지도 없음 | `MAP=` 채우기 |
| `topic /odom: no data` | 로봇이 안 켜짐, 또는 다른 `ROS_DOMAIN_ID` | 로봇 bringup 확인 |
| `the wheel controller still publishes odom -> base_footprint` | `ODOM_TF_OFF=no`인데 TF가 켜져 있음 | `ODOM_TF_OFF=auto` |
| RViz에서 로봇이 지도와 어긋남 | 시작 위치가 설정과 다름 | 2D Pose Estimate |
| 로봇이 지그재그 / 늦게 반응 | 위치 추정이나 제어를 노트북에서 돌림 (Wi-Fi 지연 최대 1초) | 전부 Pi에서 실행 |
| ros2_control `Overrun` 경고가 많음 | Pi CPU 부족 | 카메라 등 무거운 노드 끄기 |
| 주행 중 로봇 데이터가 1초 끊김 | OpenCR 통신 끊김 (실험 중 한 번, 배터리 교체 후 재발 없음) | 배터리, USB 케이블 확인 |

---

## 5. 검증 상태 (2026-12-09)

| 항목 | 상태 |
|---|---|
| 제어기와 위치 추정의 주행 결과 | 실험한 로봇(waffle_mpx)에서 측정 |
| `run.sh check`, `localize` | 노트북에서 실제 로봇 녹화를 재생해 확인 |
| `odom_tf_off.sh` | LogiCat mock 로봇에서 TF가 꺼지고 `/odom` 50 Hz 유지 확인 |
| **팀원 로봇에서 실행** | **안 함** |
| coin_d4 LiDAR의 `YC_DESKEW` | 측정 안 함 (0으로 둠) |
| 플래너 경로로 제어기 실행 | 연결 부분이 아직 없음 (2장) |
