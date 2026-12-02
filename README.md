# LogiCat

## 빌드

```bash
cd ~/GIT/LogiCat
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

다른 작업 공간(예: `~/waffle_mpx`)을 같은 터미널에서 함께 source하지 않습니다. 같은 이름의 패키지가 겹칩니다.

## Isaac Sim 6.1에서 실행

터미널마다 `source install/setup.bash`를 하고, 시뮬레이터와 제어 노드에 같은 `ROS_DOMAIN_ID`를 씁니다. Isaac Python 경로는 이 PC 기준입니다.

```bash
# 터미널 1: URDF를 만들고 Isaac 장면을 띄운다 (--headless는 창 없이)
export ROS_DOMAIN_ID=43
mkdir -p simulation
python3 src/tools/export_urdf.py simulation/waffle.urdf
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" \
  ~/pa-course/.venv-isaacsim/bin/python src/sim/scene.py simulation/waffle.urdf --output simulation

# 터미널 2: 실물과 같은 컨트롤러를 Isaac 토픽에 연결한다
export ROS_DOMAIN_ID=43
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac

# 터미널 3: 키보드 조작
export ROS_DOMAIN_ID=43
ros2 run turtlebot3_manipulation_bringup teleop --ros-args -p use_sim_time:=true
```

`simulation/`에는 변환한 URDF, 로봇 USD(`waffle.usda`), 장면(`scene.usda`)이 생기며 git에서 제외됩니다. Cartographer·Nav2·탐색 launch에는 `use_sim_time:=true`를 붙입니다.

`scene.py` 옵션:

| 옵션 | 내용 |
|---|---|
| (없음) | 4 × 4 m 연습용 방 |
| `--world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0` | 프로젝트 3 공통 맵(4.4 × 6.3 m, 내부 벽 W1~W10)과 시작 구역 |
| `--obstacle bypass` / `blocking` | 공통 맵의 장애물 상자(우회 가능 / 공간 3 입구 막음) |
| `--no-cameras` | D435 렌더링을 끈다. LiDAR만 쓰는 실행에서 빠르다 |
| `--arm-pose J1 J2 J3 J4 GRIPPER` | 팔 시작 자세. 기본값은 주행 자세(0, −1.0, 0.7, 0.3 rad, 그리퍼 −0.010 m). 실물을 bringup하면 드라이버가 팔을 이 자세(`arm_ready_positions`)로 옮긴다. 접힌 휴식 자세는 `0.0353 -2.0862 1.5171 0.6865 -0.010` |

공통 맵 에셋은 `~/GIT/project3_isaac_assets /project3_isaac_assets`(2026-11-29판)에서 장면에 필요한 USD·텍스처와 README, 도면만 `src/sim/worlds/project3/`로 옮겼습니다. 3D 프린팅 STL, 회차 추첨, 재생성 도구는 가져오지 않았습니다.

### LiDAR만 쓰는 Auto SLAM (공통 맵)

```bash
# 터미널 1
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/pa-course/.venv-isaacsim/bin/python src/sim/scene.py \
  simulation/waffle.urdf --output simulation \
  --world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0 --no-cameras
# 터미널 2
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac
# 터미널 3: Cartographer + Nav2 + explore_lite (explore_lite는 15초 뒤 시작)
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py use_sim_time:=true start_rviz:=true
# 끝나면 지도 저장
ros2 run nav2_map_server map_saver_cli -f simulation/maps/project3 --ros-args -p use_sim_time:=true
```

주행 자세는 ros2_control xacro의 `arm_ready` 한 곳에서 정합니다. 실물 bringup 이동, mock 초기값, Isaac 시작 자세가 모두 이 값을 씁니다(`scene.py`의 `ARM_READY`는 같은 값을 따로 적어 둔 것). OpenCR 펌웨어(ROBOTIS turtlebot3_manipulation, 버전 5)는 팔 자세를 저장하지 않고, 전원을 켤 때 있던 자리에서 토크만 겁니다.

Cartographer는 LiDAR와 바퀴 odom만 쓰고(IMU 끔), Nav2 비용 지도도 `/scan`만 씁니다. 높이 70 mm인 물품 받침대는 LiDAR(바닥에서 0.132 m)보다 낮아 지도와 비용 지도에 나타나지 않습니다.

Isaac은 평가용으로 차체(`base_footprint`)의 실제 자세를 `/isaac/ground_truth/pose`(프레임 `isaac_world`)로 냅니다. TF에는 넣지 않으므로 로봇 스택은 이 값을 쓰지 않습니다.

Isaac Lab에서 같은 로봇 USD를 불러와 짧게 굴려 보려면 다음을 실행합니다.

```bash
~/pa-course/IsaacLab-6.1/.venv/bin/python src/sim/lab_demo.py simulation/waffle.usda --steps 240
```

## 실물 로봇

```bash
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```

하드웨어 없이 제어 구성만 볼 때는 `mode:=mock`을 씁니다.

Pi(`windforce08-rbp4.local`)는 `ROS_DOMAIN_ID=31`을 씁니다. Pi 주소는 공유기가 자동으로 정하므로 재부팅하면 바뀔 수 있습니다(2026-12-01 10.2.150.217, 12-02 10.2.150.188). PC에서 `getent hosts windforce08-rbp4.local`로 확인하고, ssh도 호스트 이름으로 접속합니다. PC 주소는 `ip -4 addr`로 확인합니다(2026-12-02 기준 10.2.150.180).

Pi의 `~/LogiCat`에는 LogiCat 패키지 7개(description, hardware, bringup, `dynamixel_sdk`, `coin_d4_driver`, `explore_lite`, `explore_lite_msgs`)와 실물용 도구(`src/tools/dev/`)만 옮겨 빌드합니다. Pi의 `~/.bashrc`는 `~/waffle_mpx`를 불러오므로, 터미널마다 LogiCat을 따로 불러옵니다.

Wi-Fi에서는 멀티캐스트 탐색이 끊기는 일이 있어, 양쪽 모두 상대 주소를 정적 피어로 지정합니다.

정적 피어만으로는 부족한 경우가 있습니다. Fast DDS는 정적 피어로 상대 컴퓨터의 앞 번호 참가자 4개(0~3번)에게만 탐색 신호를 보냅니다. 2026-12-02에는 PC에서 RViz와 녹화를 먼저 띄웠습니다. 그래서 Cartographer가 4번과 5번을 받았고, Pi의 Nav2가 `/map`과 `map → odom`을 받지 못해 활성화에 실패했습니다. 이를 막으려고 PC 터미널에서는 범위를 20으로 넓힌 설정 파일(`src/tools/dev/fastdds_peers.xml`)을 씁니다.

```bash
# Pi 터미널마다
source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=10.2.150.180   # PC 주소
# PC 터미널마다
source /opt/ros/lyrical/setup.bash && source ~/GIT/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=$(getent hosts windforce08-rbp4.local | awk '{print $1}')   # Pi 주소
export FASTDDS_DEFAULT_PROFILES_FILE=~/GIT/LogiCat/src/tools/dev/fastdds_peers.xml

# Pi: bringup
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```

bringup하면 드라이버가 팔을 주행 자세로 옮깁니다. 종료(Ctrl+C)하면 팔을 접은 뒤 토크를 끕니다. 시작할 때 "There is no status packet!" 오류가 한 번 나오는 것은 매번 있는 일입니다.

RealSense D435는 기본으로 띄우지 않습니다(`camera:=false`). 카메라를 그리퍼로 옮기는 동안 떼어 둔 상태라, 예전처럼 늘 띄우면 장치를 찾지 못한 노드가 6초마다 검색하며 Pi 메모리 94 MB를 차지했습니다(2026-12-02). 카메라를 달면 `camera:=true`를 붙입니다.

bringup은 배터리 상태도 `/battery_state`(`sensor_msgs/BatteryState`, 약 22 Hz)로 냅니다. 전압과 OpenCR이 계산한 잔량이 들어 있고, 잔량은 0~100 값입니다. 완충 직후 12.2 V를 확인했습니다(2026-12-02). 한 개로 약 65분 썼습니다(2026-12-01, 팔 토크를 계속 켠 상태).

제어 주기: OpenCR과의 통신은 한 번 주고받을 때마다 펌웨어 루프 한 바퀴(토크가 켜져 있으면 약 20 ms)를 기다립니다. 드라이버는 매 주기 바퀴 명령만 보내고(펌웨어 단위가 0.01 m/s, 0.01 rad/s라서 가장 가까운 단위로 반올림. 2026-12-02 저녁까지는 버림이라 0.078 m/s가 0.07로 갔음), 하트비트는 0.2 s마다, 팔·그리퍼 목표는 바뀔 때나 2 s마다 보냅니다(`heartbeat_period`, `arm_refresh_period`). 그래서 한 주기가 약 40 ms이고, 실제 갱신은 약 21 Hz입니다(예전에는 매 주기 6번 주고받아 6.8 Hz). 컨트롤러 매니저는 50 Hz(`hardware_update_rate`)로 둡니다. 주기를 넘긴 회차는 다음 칸까지 기다리므로, 20 Hz로 맞추면 오히려 14.8 Hz로 떨어졌습니다. overrun 경고는 초당 1~2줄 나옵니다.

OpenCR 바퀴 엔코더는 ROS bringup이 꺼져 있는 동안에도 누적될 수 있습니다. 하드웨어 드라이버는 활성화 순간의 엔코더 값을 기준점으로 저장하고 이후 읽기에서 빼서, 새 bringup의 odom이 0에서 시작하도록 합니다. 수정은 Pi `~/LogiCat`에 반영해 빌드했고, 2026-12-01 바퀴를 띄운 상태의 bringup에서 초기 odom이 원점 부근임을 확인했습니다.

### 실물 Auto SLAM (Nav2 제어는 Pi, Cartographer는 PC)

바퀴·팔 하드웨어 제어기, Nav2, explore_lite는 Pi에서 실행해 `/cmd_vel` 제어 루프를 Pi 안에 둡니다. Pi에는 Cartographer ROS 패키지가 없어 지도 작성은 PC에서 합니다. PC의 Cartographer가 `/map`과 `map → odom` TF를 내고, Pi의 Nav2가 이를 받습니다. 그래서 PC와 Pi 사이에는 센서, 지도, TF만 오갑니다.

설정은 2026-12-01 실물 시험으로 정했습니다.
- **속도:** 0.08 m/s, 0.4 rad/s. 0.1 m/s, 0.8 rad/s에서 지도에 이중 벽과 휜 모서리가 생겼습니다. 원인은 LiDAR 드라이버의 스캔 시각 오류(수정함)와 빠른 회전이었습니다.
- **후진:** 후진과 BackUp 복구를 끕니다. 후방 약 ±19°가 팔 받침에 가려 LiDAR가 못 봅니다.
- **해상도:** 지도와 코스트맵 모두 3 cm입니다. 2 cm에서는 얇은 칸막이가 끊겼습니다.
- **360° 회전:** 탐색 전에 한 번 돌아서 가려진 뒤쪽을 지도에 넣습니다. 안 돌면 처음 몇 목표가 2초마다 바뀌었습니다.

**터미널 설정:** 위 "실물 로봇"의 터미널 설정을 먼저 합니다. Pi 터미널에서는 `D=$(date +%Y%m%d)`도 정합니다. Pi 쪽 launch 출력은 `tee -ia`로 날짜별 로그에 붙여 씁니다. `-i`는 Ctrl+C를 눌렀을 때 tee가 launch보다 먼저 꺼지지 않게 합니다. bringup이 팔을 접는 정상 종료가 끝까지 기록됩니다.

```bash
# ① Pi: bringup (팔이 주행 자세로 움직임)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_$D.log

# ② Pi: 출발 전 점검 (읽기 전용, 주행 명령 없음)
ros2 run turtlebot3_manipulation_bringup robot_diagnostics   # odom 원점, 시각 차이 0.3 s 미만, 최근접 점
ros2 topic echo --once /battery_state --field voltage        # 완충 약 12.2 V

# ③ PC: 원본 데이터 녹화 (Cartographer보다 먼저 시작)
bash src/tools/dev/record_slam_bag.sh run1   # simulation/records/<날짜>/autoslam_real/bags/run1

# ④ PC: Cartographer(3 cm)와 RViz
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false
rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz

# ⑤ Pi: Nav2
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py \
  start_cartographer:=false start_nav2:=true start_explore:=false \
  max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false 2>&1 | tee -ia ~/nav2_$D.log

# ⑥ Pi: 제자리 360° 회전. ②의 최근접 점이 0.32 m 이상일 때만 (뒤 모서리 회전 반경 0.26 m)
ros2 action send_goal /spin nav2_msgs/action/Spin "{target_yaw: 6.283, time_allowance: {sec: 45}}"

# ⑦ Pi: 탐색 시작
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py \
  start_cartographer:=false start_nav2:=false start_explore:=true explore_delay:=1.0 2>&1 | tee -ia ~/explore_$D.log

# ⑧ Pi: 감시. 30초마다 한 줄, 최대 900 s
python3 ~/LogiCat/src/tools/dev/real_explore_watch.py $(date +%s) 900 30 90
# 중지가 필요하면 (탐색을 멈추고 Nav2 목표를 모두 취소):
bash ~/LogiCat/src/tools/dev/real_estop.sh   # PC 주소가 바뀌었으면 앞에 PC_IP=<주소>

# ⑨ PC: 지도를 저장한 뒤 ③의 녹화를 Ctrl+C로 끝냄
ros2 run nav2_map_server map_saver_cli -f simulation/records/$(date +%F)/autoslam_real/map_run1 \
  --ros-args -p map_subscribe_transient_local:=true
ros2 bag info simulation/records/$(date +%F)/autoslam_real/bags/run1   # /scan 약 10 Hz인지 확인(12-02 run2는 /tf 일부가 빠짐)
```

**⑧ 감시 출력 읽는 법**
- 감시는 다음 경우에 끝납니다: 탐색 완료, 90초 동안 odom 5 cm 미만 이동, 배터리 11.0 V 미만(최근 10초 중앙값).
- 배터리가 11.2 V 아래로 내려가면 경고를 냅니다. 이 두 전압은 방전 곡선을 재기 전의 임시값입니다.
- `repl`은 explore가 진행 중인 목표를 바꾼 횟수입니다. 이때마다 Nav2(Lyrical)가 "NavigatorMutex: Major error!"를 찍지만, 목표 교체는 정상으로 됩니다.

**종료 순서:** 탐색 → 지도 저장(⑨) → 녹화 → Nav2 → Cartographer → bringup(Ctrl+C, 팔을 접고 토크를 끔). Pi 로그는 PC로 옮겨 둡니다.

```bash
# PC
mkdir -p simulation/records/$(date +%F)/autoslam_real/pi_logs
scp "windforce08@windforce08-rbp4.local:~/*_$(date +%Y%m%d).log" simulation/records/$(date +%F)/autoslam_real/pi_logs/
```

**주의**
- **지도 작성 중에는 로봇을 손으로 옮기지 않습니다.** 바퀴 odom은 손으로 옮긴 이동을 모릅니다. 옮겼다면 Cartographer와 Nav2를 다시 띄우고, 녹화도 새 이름으로 다시 시작합니다. Cartographer를 띄우기 전이라면, 바퀴가 굴러가지 않게 들어서 옮기면 됩니다.
- **탐색 막바지에 시간을 오래 쓸 수 있습니다.** 2026-12-02 Isaac 시험에서는 140초에 빈 바닥을 다 덮었습니다. 그런데 벽 바로 앞에 생긴 탐색 경계를 목표로 잡아 280초를 더 돌았습니다. RViz에서 미로가 다 덮였는데 `fail`만 늘면 ⑧의 중지 명령을 쓰고 지도를 저장합니다.
- **ssh 같은 비대화형 셸에서 백그라운드로 띄울 때는** `&` 대신 `setsid -f`를 씁니다. `&`로 띄운 launch는 SIGINT를 무시합니다.
- `robot_diagnostics`는 주행 명령을 보내지 않고 `/scan`, `/odom` 수신과 발행 시각 차이만 봅니다. 시각 차이가 0.3 s를 넘으면 원인을 확인하기 전까지 주행을 시작하지 않습니다.
