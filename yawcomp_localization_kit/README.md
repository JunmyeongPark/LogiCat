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
├── run.sh                          위치 추정 실행 (check / localize / odom-tf-off / start-pose)
├── config/
│   ├── robot.env                   로봇마다 바꾸는 설정
│   └── localization.yaml           AMCL / 지도 서버 / collision_monitor 파라미터
├── launch/localization.launch.py   위치 추정 노드를 한 번에 실행
├── scripts/odom_tf_off.sh          바퀴 컨트롤러의 odom TF를 실행 중에 끄기
├── tools/
│   ├── pp_controller.py            ★ 종·횡제어기 (Pure Pursuit + 속도 프로파일)
│   ├── imu_odom.py                 자이로 회전 odom + yaw_compensation (Python 원본, IMPL=python)
│   ├── yaw_compensation_node.py    스캔에서 벽 방향 구하기 (imu_odom.py가 불러 씀)
│   ├── scan_self_filter.py         로봇 몸에 맞은 LiDAR 점 제거 (Python 원본)
│   ├── scan_throttle.py            AMCL 4 Hz용 스캔 (Python 원본)
│   └── start_pose_fit.py           스캔을 지도에 맞춰 시작 위치 찾기 (start-pose)
├── sim/                            로봇 없이 RViz로 시뮬레이션 (6장)
└── COLCON_IGNORE                   colcon 빌드에서 이 폴더를 건너뜀

../logicat_localization/            ★ 위 세 Python 노드의 C++ 버전 (기본으로 이것을 씀, IMPL=cpp)
├── include/logicat_localization/core.hpp   계산 부분 (ROS 없음): 자이로 odom, yaw_compensation, 벽 방향, 4 Hz, 몸 상자
└── src/imu_odom_node.cpp, scan_self_filter_node.cpp, scan_throttle_node.cpp
```

키트 자체는 빌드가 필요 없습니다. 위치 추정 보조 노드 3개는 기본으로 C++ 패키지 `logicat_localization`을 쓰므로 그것만 한 번 빌드합니다 (3-2). 빌드하지 않고 쓰려면 `IMPL=python`.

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
LiDAR ──/scan──► scan_self_filter ──/scan_filtered──► imu_odom ──TF odom→base_footprint
                         │                 (벽 방향 = ψ_ref, 10 Hz)   ψ = ψ_imu + Δψ
                         ▼
                   scan_throttle (4 Hz) ──/scan_amcl──► AMCL ──TF map→odom
                                                   지도 서버 ──/map
               collision_monitor: /cmd_vel_smoothed ──► /cmd_vel (부딪히기 1.2초 전부터 감속)
```

| 노드 | 하는 일 |
|---|---|
| `scan_self_filter` | LiDAR 점 중 로봇 몸(`FOOTPRINT` 상자) 안에 떨어지는 점을 지움 |
| `imu_odom` | 바퀴로 이동 거리, 자이로로 회전을 계산해 odom → base_footprint를 냄. 처음 2초 동안 서 있는 자이로 값으로 영점을 잡음 |
| yaw_compensation (`imu_odom` 안) | 스캔으로 본 벽 방향(ψ_ref)과 **같은 시각의** 자이로 방향(ψ_imu, 앞뒤 샘플 보간)의 차이 Δψ를 10 %씩 반영. 5° 넘게 튀는 값과, 0.15 rad/s보다 빨리 도는 동안의 스캔은 버림 |
| `scan_throttle` + AMCL | AMCL이 움직임과 상관없이 4 Hz로 갱신 |
| collision_monitor | 제어기 명령(`/cmd_vel_smoothed`)을 받아 충돌이 1.2초 안이면 줄여서 `/cmd_vel`로 냄 |

- **바퀴 odom TF는 꺼야 합니다.** base_footprint의 부모(odom)는 하나여야 하는데, imu_odom이 그 TF를 냅니다. `run.sh`가 실행 중인 바퀴 컨트롤러에서 자동으로 끕니다(`scripts/odom_tf_off.sh`: 컨트롤러를 잠깐 내렸다 올림, 바퀴가 약 1초 멈춤). `/odom` 토픽은 계속 나옵니다.
- **벽 방향을 기준으로 쓰므로** 경기장 벽이 서로 직각(0°/90°)이어야 합니다. 실험한 방은 0.8° 안에서 직각이었습니다.
- 보조 노드 3개는 `nice 10`으로 실행해서 Pi에서 ros2_control 루프를 방해하지 않게 했습니다.
- **C++ 버전 (`logicat_localization`, 2026-12-11):** 세 노드는 C++로 옮겼고 기본으로 C++ 버전을 씁니다.
  - 같은 메시지를 같은 순서로 넣으면 Python과 결과가 똑같습니다(로봇 녹화 5,163개 위치, yaw_compensation 481번 갱신에서 차이 0).
  - CPU는 노트북에서 로봇 녹화로 재서, 보조 노드 3개가 약 1/4(4.0 → 1.0 %), 위치 추정 전체가 약 1/2(6.1 → 3.0 %, 코어 하나 기준)로 줄었습니다. Pi에서는 아직 재지 않았습니다.
  - C++ `imu_odom`은 `/odom_imu` 토픽을 기본으로 내지 않습니다(같은 위치가 TF로 나가고, LogiCat에서 이 토픽을 읽는 곳이 없음). 필요하면 파라미터 `publish_odom_topic:=true`.
  - Python 버전은 `IMPL=python`으로 그대로 쓸 수 있습니다.

### 3-2. 준비 (처음 한 번, [Pi])

필요한 패키지:
```bash
sudo apt install ros-$ROS_DISTRO-nav2-amcl ros-$ROS_DISTRO-nav2-map-server ros-$ROS_DISTRO-nav2-collision-monitor ros-$ROS_DISTRO-nav2-lifecycle-manager python3-numpy python3-yaml
```

C++ 보조 노드 빌드 (로봇 워크스페이스에서, LogiCat이 들어 있는 곳):
```bash
colcon build --packages-select logicat_localization
```
그다음 워크스페이스의 `install/setup.bash`를 source합니다(또는 `robot.env`의 `WS_SETUP`에 그 경로). `./run.sh check`가 패키지를 찾는지 확인합니다.

내 로봇 설정 파일 만들기:
```bash
cd ~/LogiCat/yawcomp_localization_kit && cp config/robot.env config/my_robot.env
```

`config/my_robot.env`에서 바꾸는 값:

| 값 | 기본값 | 설명 |
|---|---|---|
| `MAP` | (비어 있음) | **꼭 넣기.** 경기장 지도 YAML 경로 |
| `START_X/Y/YAW` | 0 0 0 | 시작할 때 로봇이 지도 위 어디에 있는지 (AMCL 초기 위치). SLAM을 출발 자리에서 시작했다면 0 0 0 |
| `START_FIT` | 1 | `localize` 뒤에 `START_X/Y`에서 `START_RADIUS` 안을 스캔으로 찾아 실제 시작 위치를 AMCL에 줌 (`start-pose`). 출발 구역 안이면 조금 비켜 서거나 방향이 달라도 됨. 잘 맞는 곳이 없으면 아무것도 보내지 않고 예전처럼 `START_X/Y/YAW`로 시작. 0이면 끔 |
| `START_RADIUS` | 0.7 | 출발 구역 반경 [m]. 도면 출발 구역(0.10~0.75 × 0.10~0.90 m)이 출발점 (0.55, 0.55)에서 0.7 m 안 |
| `WS_SETUP` | (비어 있음) | 로봇 워크스페이스 `setup.bash`를 자동으로 source하려면 |
| `SCAN_TOPIC` / `IMU_TOPIC` | `/scan` / `/imu` | 토픽 이름이 다르면 |
| `FOOTPRINT` | Waffle + 팔 상자 | 로봇 모양이 다르면 |
| `YC_DESKEW` | 0 | 도는 동안 스캔 휨 보정. 실험한 LDS-03은 −1로 측정했음. 팀 coin_d4는 측정 전이라 0(끔) |
| `ODOM_TF_OFF` | auto | 바퀴 odom TF를 자동으로 끌지. 로봇을 이미 TF 꺼진 상태로 켰다면 no |
| `AMCL_HZ` | 4 | AMCL 고정 갱신 주기. `motion`이면 움직일 때만 갱신 (5 cm / 0.1 rad). 예전처럼 비워 두면 `motion`과 같음 |
| `IMPL` | cpp | 보조 노드 3개: `cpp` = C++ 패키지 `logicat_localization` (빌드 필요), `python` = `tools/*.py` |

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
4. AMCL 위치가 어긋나 있으면 스캔을 지도에 맞춰 시작 위치를 잡습니다 (다른 터미널, 로봇은 움직이지 않음).
```bash
./run.sh -c config/my_robot.env start-pose
```
   - AMCL 위치 근처에서 먼저 맞춰 보고, 잘 안 맞으면(85 % 미만) 지도 전체를 찾습니다.
   - 경기장이 거의 대칭이면 두 후보가 비슷하게 맞습니다. 그때는 아무것도 보내지 않고 후보 목록만 보여 줍니다(종료 코드 2). RViz에서 실제 위치를 보고 `start-pose --pick=N`, 또는 대략 위치를 알면 `start-pose --near=X,Y`로 다시 실행합니다.
   - `--dry-run`은 결과만 보여 주고 AMCL에 보내지 않습니다.
   - `robot.env`의 `START_FIT=1`(기본)이면 `localize`가 켜진 뒤 `START_X/Y` 주변(`START_RADIUS`)에서 이 과정을 자동으로 합니다.
   - 그래도 안 되면 [노트북] RViz의 **2D Pose Estimate**로 맞춥니다 (같은 `ROS_DOMAIN_ID`, Fixed Frame `map`).

Ctrl+C로 끕니다. 끈 뒤에도 바퀴 odom TF는 꺼진 채로 있으므로, 원래대로 쓰려면 로봇 bringup을 다시 켭니다.

### 3-4. 나오는 것

| 토픽 / TF | 내용 |
|---|---|
| TF `map → odom` | AMCL |
| TF `odom → base_footprint`, `/odom_imu` | imu_odom (50 Hz) |
| `/amcl_pose` | AMCL 위치 |
| `/scan_filtered` | 몸 점을 지운 스캔 |
| `/cmd_vel_smoothed` → `/cmd_vel` | 제어기는 `/cmd_vel_smoothed`로 보내면 collision_monitor를 거쳐 로봇에 감 |

### 3-4-1. 시작 위치 자동 맞춤(start-pose)을 받을 때 주의 (2026-12-11)

`localize`가 켜진 뒤 출발 구역 안에서 스캔으로 시작 위치와 방향을 찾아 AMCL에 주는 기능(`START_FIT`, `start-pose`, `tools/start_pose_fit.py`)이 들어왔습니다. 받기 전에 아래를 확인합니다.

1. **`config/robot.env` 원본을 직접 고쳐 쓰고 있었다면 `git pull`이 거부됩니다.** 이번 변경으로 `robot.env`에 두 줄(`START_FIT`, `START_RADIUS`)이 추가됐기 때문입니다. 고친 값을 `config/my_robot.env`로 옮기고, 원본을 되돌린 뒤(`git checkout -- config/robot.env`) 받습니다. 처음부터 `my_robot.env`를 복사해 쓰고 있었다면 상관없습니다.
2. **`my_robot.env`는 고치지 않아도 됩니다.** `START_FIT`과 `START_RADIUS` 줄이 없으면 `run.sh`가 기본값(`START_FIT=1`, 반경 0.7 m)을 씁니다. 예전처럼 끄려면 `START_FIT=0`을 넣습니다.
3. **`START_X/Y/YAW`가 지금 쓰는 지도의 출발점이어야 합니다.** 이 점 주변(`START_RADIUS`)에서만 찾기 때문입니다.
   - 팀 미로 지도 `maps/arena_p3.yaml` (원점 = 테이프 외곽 왼쪽 아래): `0.55 0.55 0` (출발 구역 0.10~0.75 × 0.10~0.90 m, 동쪽을 봄)
   - 출발 자리에서 Cartographer로 만든 지도 (원점 = 출발점): `0 0 0`
   - 출발점이 틀리면 엉뚱한 곳에서 찾다가 실패합니다. 그때는 아무것도 보내지 않고, 예전처럼 `START_X/Y/YAW`로 시작합니다.
4. **출발 구역 안이면 위치와 방향은 아무렇게나 둬도 됩니다.** 다만 라이다가 벽을 충분히 봐야 합니다(스캔 점의 85 % 이상이 지도 벽에 맞아야 보냄). 사람이나 물건이 로봇을 둘러싸면 실패할 수 있습니다.
5. **위치가 잡힌 뒤에 미션을 시작합니다.** `localize` 후 약 8초 뒤(`START_FIT_DELAY`) `published /initialpose ...`가 찍힙니다. 실패하면 `start pose not set ...` 안내가 나옵니다. 그때는 `./run.sh start-pose --near=X,Y`나 RViz 2D Pose Estimate로 맞춥니다.
6. **라이다 위치는 TF(URDF)에서 읽습니다.** 로봇마다 다른 숫자를 넣을 필요가 없습니다. 단, bringup(robot_state_publisher)이 켜져 있어야 합니다.

확인한 것:
- 가짜 지도·스캔: 출발점에서 30 cm, 30°까지 비켜 서도 1 cm 안으로 찾음
- 실물 1대(`robot:=mine`, 2026-12-11): 출발 구역 안 −95° 방향을 찾았고 RViz와 일치. 구역 안 1등 100 %, 2등 57 %

### 3-5. AMCL 움직임 모델: Omni (2026-12-10)

`config/localization.yaml`의 `robot_model_type`을 `nav2_amcl::DifferentialMotionModel`에서 **`nav2_amcl::OmniMotionModel`** 로 바꿨습니다. 느리게 후진할 때 AMCL이 실제 이동을 절반 정도만 따라가는 문제 때문입니다.

**증상** (waffle_mpx, `logicat_control` control_master REVERSE 0.05 m/s, big S 경로):
- 바퀴 odom과 LiDAR 벽 거리는 둘 다 1.2~1.4 m 후진을 똑같이 쟀습니다.
- 그런데 AMCL은 그중 **40~60 %만** 움직였다고 계산했습니다.
- 그래서 제어기는 아직 곡선 전이라고 판단하고 계속 직진 후진해서, 뒷벽 쪽으로 갔습니다.

**원인**: Differential 모델은 AMCL 갱신 사이의 이동이 **1 cm 미만이면 이동 방향을 로봇 정면으로** 처리합니다.
- 전진할 때는 정면이 맞으니 문제가 없습니다.
- 후진할 때는 뒤로 0.8 cm 간 것을 앞으로 0.8 cm 간 것으로 처리해서, 파티클을 반대로 옮깁니다.
- 0.05 m/s로 4 Hz 갱신이면 한 번에 1.0~1.5 cm라서 이 경계에 걸립니다.

**확인** (같은 bag을 새 AMCL에 재생하면서 설정만 바꿈):

| 조건 | AMCL이 따라간 비율 |
|---|---|
| Differential, 10 Hz (갱신당 0.5 cm) | 37 % |
| Differential, 실차 4 Hz (갱신당 1.0~1.5 cm) | 50~59 % |
| **Omni, 4 Hz** | **96 %** (10 Hz에서도 98 %) |
| 전진 미션 주행: Differential → Omni | 87 % → 90 % (나빠지지 않음) |

AMCL을 더 자주 돌리면 갱신당 이동이 작아져서 오히려 나빠집니다. Omni는 odom이 준 이동(dx, dy)을 방향 그대로 쓰기 때문에 1 cm 규칙이 없습니다. 옆방향 노이즈는 기존 `alpha5`를 씁니다.

**실차 후진 Pure Pursuit 결과** (Omni 적용 후):
- 조건: big S 4.45 m 왕복, 두 구간 모두 후진, 0.08 m/s, control_master fixed L_d
- 결과: 6개 구간 모두 성공했습니다. 각 구간 첫 0.3 m(출발 오프셋)는 점수에서 뺐습니다.

| L_d | 두 구간 RMSE / 최대 | 끝점 오차 |
|---|---|---|
| 0.10 | 0.91 / 3.04 cm | 2.0 / 5.4 cm |
| **0.12** | 0.97 / **2.56** cm | **1.6 / 1.8 cm** |
| 0.15 | 1.08 / 2.78 cm | 5.1 / 2.9 cm |

- 후진도 전진과 같은 **L_d 0.12**가 적당합니다. 후진 오차가 전진(12-04 big_s 0.8~1.2 cm)과 같은 수준입니다.
- 멈춘 뒤 AMCL과 스캔-지도 매칭의 차이는 6번 중 5번이 0.0 cm였습니다.
- 0.08 m/s면 갱신당 1 cm를 넘기 때문에 Differential로도 비슷하게 나옵니다. Omni가 꼭 필요한 건 0.05 m/s 이하로 느리게 후진할 때입니다(precise 도착, 좁은 곳 후진). 이 조건은 bag 재생으로만 확인했습니다.

---

## 4. 문제 해결

| 증상 | 원인 | 해결 |
|---|---|---|
| `set MAP in ...` | 설정 파일에 지도 없음 | `MAP=` 채우기 |
| `topic /odom: no data` | 로봇이 안 켜짐, 또는 다른 `ROS_DOMAIN_ID` | 로봇 bringup 확인 |
| `the wheel controller still publishes odom -> base_footprint` | `ODOM_TF_OFF=no`인데 TF가 켜져 있음 | `ODOM_TF_OFF=auto` |
| RViz에서 로봇이 지도와 어긋남 | 시작 위치가 설정과 다름 | `./run.sh start-pose` (또는 `START_FIT=1`), 안 되면 2D Pose Estimate |
| 로봇이 지그재그 / 늦게 반응 | 위치 추정이나 제어를 노트북에서 돌림 (Wi-Fi 지연 최대 1초) | 전부 Pi에서 실행 |
| ros2_control `Overrun` 경고가 많음 | Pi CPU 부족 | 카메라 등 무거운 노드 끄기 |
| 느리게 후진하면 AMCL이 덜 움직이고 경로를 벗어남 | `DifferentialMotionModel`의 1 cm 규칙 (3-5) | `robot_model_type: nav2_amcl::OmniMotionModel` (기본값) |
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
| AMCL Omni 모델 (2026-12-10) | 실험한 로봇에서 후진 big S 왕복(0.08 m/s)으로 확인. 0.05 m/s 실차와 팀원 로봇은 안 함 |

---

## 6. 시뮬레이션 (RViz, 로봇 없이) [노트북]

로봇 하드웨어만 가짜로 만들고, **위치 추정(이 키트의 launch 그대로)과 `logicat_control` control_master(Pure Pursuit)는 실물과 같은 코드**로 돌립니다. RViz에서 목표를 찍으면 경로를 만들어 control_master에 보냅니다.

```
sim/robot_sim.py ──/odom (바퀴, 방향 오차 3 %)·/imu (자이로, 바이어스 0.003 rad/s)·/scan (지도에서 광선 추적, 뒤 ±19° 안 보임)
      ▲ /cmd_vel                       ▼
collision_monitor ◄─ control_master ◄─ /track/goal ◄─ sim/click_planner.py ◄─ RViz "2D Goal Pose"
                         ▲ TF map→base_footprint
      launch/localization.launch.py (scan_self_filter, imu_odom + yaw_compensation, scan_throttle 4 Hz, AMCL, map_server)
```

| 파일 | 하는 일 |
|---|---|
| `sim/sim.sh` | 실행. 도메인 95, localhost만(실물 로봇에 닿지 않음). 워크스페이스는 `WS_SETUP`(기본 `~/logicat_ws/install/setup.bash`) |
| `sim/sim.launch.py` | 가짜 로봇 + URDF(robot_state_publisher) + 위치 추정 + control_master + click_planner + RViz |
| `sim/robot_sim.py` | 가짜 OpenCR·LiDAR. 바퀴 응답은 실측값(지연 0.07 s, 시정수 0.03 s, 0.01 단위). 몸 상자(`FOOTPRINT`)가 벽에 닿으면 멈추고 `contact` 경고 |
| `sim/click_planner.py` | 클릭한 목표까지 A* 경로(벽에서 0.21 m 이상, 가능하면 0.30 m) → `TrackGoal`. 팀 플래너가 아니라 시험용 |
| `sim/sim.rviz` | 지도, 스캔, AMCL 파티클, 보낸 경로(노랑), **실제 경로(초록)**, **추정 경로(보라)**, 실제 자세 화살표 |

빌드 (처음 한 번): `cd ~/logicat_ws && colcon build --packages-select logicat_interfaces logicat_localization logicat_control turtlebot3_manipulation_description`

```bash
sim/sim.sh                                          # 팀 미로 arena_p3, 출발 (0.55, 0.55, 0°)
sim/sim.sh start_error_x:=0.08 start_error_yaw:=8   # 로봇이 AMCL 시작 위치와 다른 곳에 서 있음
sim/sim.sh yawcomp:=off gyro_bias:=0.01             # yaw_compensation 없이 비교
sim/sim.sh reverse:=true start_x:=1.2               # 찍은 목표로 후진(REVERSE)
sim/sim.sh precise:=false                           # 팀 NORMAL 도착 기준 0.25 m (기본은 precise_end 0.02 m + 찍은 방향)
```

- RViz 위 도구 **2D Goal Pose**로 목표와 마지막 방향을 찍습니다. **2D Pose Estimate**는 AMCL에 갑니다(실물과 같음).
- 다른 터미널에서 보려면 `export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
- 주의:
  - precise_end는 끝에서 제자리 회전하므로, 벽에서 0.29 m 안의 목표면 `click_planner`가 경고합니다(몸 상자 뒤 모서리 반경 0.26 m). 좁은 막다른 곳에서는 실제로 벽에 닿고 멈춥니다.
  - REVERSE는 로봇 **뒤가 경로 쪽을 보고 있어야** 합니다. control_master는 REVERSE에서 출발 제자리 회전을 하지 않아서, 뒤가 반대쪽이면 반대로 후진합니다(미션은 들어온 길로 되돌아갈 때만 씀).

확인 (2026-12-11, 노트북):

| 경우 | 결과 |
|---|---|
| 전진 5곳 (시작 8 cm·8° 어긋남) | 막다른 곳 1곳 빼고 모두 SUCCEEDED, 도착 1~8 cm. 추정−실제 위치 평균 3.3 cm |
| 후진 0.6 m | SUCCEEDED, 도착 2.8 cm, 추정−실제 평균 0.8 cm |
