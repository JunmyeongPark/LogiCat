# 실물 시험 가이드 (자기 로봇을 가진 팀원용)

자기 로봇에서 미션을 처음 돌릴 때 따라 하는 순서다. 띄우기 → 하드웨어 감시 → 부품별 단독 시험 → 지도 → 미션 1회 순서이고, 단계마다 통과 기준과 재서 적을 값이 있다.

- 기준 브랜치: `planning/bin-first-mission`
- 명령 설명: [real-robot-bringup.md](real-robot-bringup.md)(띄우는 순서·끄기)
- 부품별 시험: `logicat_perception/README.md`(`/detect`), `logicat_executor/README.md`(집기·놓기)
- 우리 로봇으로 하려던 날짜판: [real-robot-test-guide-2026-12-08.md](real-robot-test-guide-2026-12-08.md)(`robot:=mine` 기준)

**이 순서를 실물에서 끝까지 돌려 본 적은 아직 없다**(2026-12-08 기준). 한 단계가 이상하면 다음 단계로 가지 말고 그 자리에서 기록한다.

## 0. 자기 값 정하기

아래 명령에서 `<...>`는 자기 값으로 바꾼다. 오른쪽 열은 우리 로봇 값이고 참고용이다. 그대로 쓰지 않는다.

| 자리 표시 | 뜻 | 우리 로봇 (참고) |
|---|---|---|
| `<PC 작업공간>` | PC의 colcon 작업 공간. 저장소는 그 아래 `src/` | `~/GIT/LogiCat` (README·install.md 예시는 `~/waffle_mpx`) |
| `<Pi 작업공간>` | Pi의 작업 공간 | `~/LogiCat` |
| `<Pi 사용자>@<Pi 호스트>` | Pi ssh 주소 | `windforce08@windforce08-rbp4.local` |
| `<Pi 주소>`, `<PC 주소>` | 같은 Wi-Fi의 IP. DHCP라 재부팅하면 바뀔 수 있다 | Pi 192.168.50.100, PC 192.168.50.10 (12-12부터 전용망, 고정). 그 전 학원 Wi-Fi: Pi 10.2.150.253, PC 10.2.150.180 (12-07) |
| `<도메인>` | 그 로봇의 ROS 도메인. 로봇마다 다른 번호를 쓴다 | 31 |
| `robot:=` | 팔 관절 영점 보정. 1절 | `team` (우리 로봇도 12-09부터. 12-08까지는 `mine`) |

Pi 주소는 mDNS가 되면 `getent hosts <Pi 호스트>.local | awk '{print $1}'`로 찾는다.

## 1. `robot:=team` / `mine` 고르기 — 틀리면 팔이 90° 돈다

| 값 | 관절 영점 보정 (joint1–4, rad) | 어느 로봇 |
|---|---|---|
| `team` (**기본값**) | `π/2 0 0 −0.733` | 팀원 로봇: joint1 모터가 90° 돌아가 조립되었고, joint4 혼이 볼트 구멍 한 칸(42°) 어긋나 있다. **12-09부터 우리 로봇(windforce08-rbp4)도 이것** |
| `mine` | `0 0 0 0` | 공식 설명서대로 조립한 로봇. 12-08까지 우리 로봇이 이것이었지만 12-07 텔레옵 때 모터 영점이 팀 로봇과 같아져서 지금은 쓰는 로봇이 없다 |

- **bringup 명령에서 `robot:=`를 빼면 된다(= team). 우리 로봇도 같다(12-09부터).** 이 가이드의 명령에는 `robot:=`가 없다.
- 잘못 고르면 bringup이 켜지자마자 팔을 준비 자세로 옮기면서 joint1(밑동)이 옆으로 약 90° 돈다. 보정값은 xacro가 정한다(`turtlebot3_manipulation_description`, `robot` 인자). 관절 상하한도 같은 인자로 바뀐다.
- **`/joint_states` 값으로는 틀린 것을 알 수 없다.** 드라이버가 보정값을 빼서 내보내므로, 보정이 틀려도 목표 자세 `[0, −0.446, −1.072, 1.985]` 근처로 나온다. 눈으로 확인한다.
  1. 처음 켤 때는 한 사람이 팔 옆에서 팔을 받칠 준비를 한다.
  2. 정상이면 접힌 팔이 차체 앞쪽으로 들리고, 밑동(joint1)은 돌지 않는다. 손목 카메라는 로봇 정면 앞 바닥을 본다.
  3. 밑동이 옆으로 돌기 시작하면 팔을 받친 채 bringup tmux 안에서 Ctrl+C를 누른다(4절 A).
  4. 다 뜬 뒤에는 RViz의 로봇 모형 팔 방향이 실물과 같은지, `/camera/color/image_raw`에 로봇 앞 바닥이 보이는지 본다.
- 모터의 Homing Offset을 바꾸는 도구(예: `tools/arm_homing.py`)를 이 로봇 팔 모터에 쓴 적이 있으면, 영점이 달라져 `team` 보정도 맞지 않을 수 있다. 위와 같은 방법으로 확인한다.
- 실행기(`logicat_executor`)의 IK 관절 한계는 team과 mine이 겹치는 구간이다. 그래서 실행기는 어느 로봇에서나 같은 값으로 쓴다.

## 2. Pi에 코드 올리고 빌드하기

Pi에서 쓰는 것은 bringup 쪽과 위치 추정([yawcomp_localization_kit](../yawcomp_localization_kit/README.md): 지도 서버·AMCL·imu_odom·collision_monitor)이다. 미션(`logicat_mission`), `/detect`(`logicat_perception`), control(`logicat_control`)은 PC에서 돌린다. 주행 중에는 Nav2 스택도 Cartographer도 띄우지 않는다(`logicat_mission/launch/real.launch.py`).

| 올릴 것 | 이유 |
|---|---|
| `turtlebot3_manipulation_bringup` | `robot.launch.py`(robot 인자), Nav2 설정 `config/nav2.yaml`(footprint), `auto_slam.launch.py` |
| `turtlebot3_manipulation_description` | URDF·xacro: robot별 보정값, 관절 한계(joint3 하한 −1.08), 준비 자세 = 관측 자세 |
| `turtlebot3_manipulation_hardware` | 실기 드라이버. 보정값(`joint_position_offsets`)을 적용한다 |
| `tools/` | Pi에서 쓰는 도구. 비상 정지 `tools/dev/real_estop.sh` 등 |
| `yawcomp_localization_kit/` | 위치 추정. 빌드하지 않고 `run.sh`로 바로 실행한다(`COLCON_IGNORE`) |
| `maps/` | 위치 추정이 쓰는 경기장 지도(예: `arena_p3.yaml`) |
| (처음 한 번) `vendor/coin_d4_driver`, `vendor/dynamixel_sdk` | LiDAR 드라이버, 드라이버가 쓰는 DYNAMIXEL SDK. Pi에 이미 빌드되어 있으면 생략 |

RealSense 드라이버(`realsense2_camera`)는 apt 패키지로 설치한다([install.md](install.md)). 위치 추정에 필요한 Nav2 AMCL·지도 서버·collision_monitor apt 패키지는 kit README 3-2절에 있다.

**Pi가 git clone이면** 브랜치를 받는다: `git -C <Pi 작업공간>/src fetch && git -C <Pi 작업공간>/src checkout planning/bin-first-mission && git -C <Pi 작업공간>/src pull --ff-only`.

**Pi가 복사본이면**(우리 Pi가 이렇다) PC에서 rsync로 올린다. 덮기 전에 Pi에만 있는 수정이 없는지 먼저 본다.
```bash
# PC, 저장소(<PC 작업공간>/src)에서
PI=<Pi 사용자>@<Pi 호스트>; PI_SRC=<Pi 작업공간>/src
ssh $PI "tar czf ~/src_backup_\$(date +%Y%m%d_%H%M).tar.gz -C $PI_SRC ."            # 백업
for p in turtlebot3_manipulation_bringup turtlebot3_manipulation_description turtlebot3_manipulation_hardware tools yawcomp_localization_kit maps; do
  rsync -n -c -r -i --exclude __pycache__ $p/ $PI:$PI_SRC/$p/                      # 미리 보기: 바뀔 파일
done
```
- 미리 보기에 Pi에서 직접 고친 파일이 보이면, 그 내용을 먼저 확인하고 살릴지 정한다.
- 괜찮으면 같은 줄에서 `-n`을 빼고 다시 실행해 올린다.

Pi에서 빌드한다(우리 Pi는 39 s 걸렸다):
```bash
cd <Pi 작업공간> && source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select \
  turtlebot3_manipulation_description turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup
# 처음이면 coin_d4_driver dynamixel_sdk도 --packages-select에 넣는다
```

빌드한 뒤 확인한다.
```bash
source install/setup.bash
X=$(ros2 pkg prefix turtlebot3_manipulation_description)/share/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf.xacro
xacro $X robot:=team | grep -E 'joint_position_offsets|lower="-1.08"'       # 우리 로봇도 robot:=team (12-09부터)
grep -n -A2 "footprint:" src/turtlebot3_manipulation_bringup/config/nav2.yaml
```
- xacro 출력: team이면 `1.5707963 0.0 0.0 -0.733`, mine이면 `0.0 0.0 0.0 0.0`이 나와야 한다. 그리고 joint3 한계 줄 `lower="-1.08"`이 있어야 한다.
- footprint는 local·global 둘 다 `[[-0.210,-0.158],[0.100,-0.158],[0.100,0.158],[-0.210,0.158]]`이어야 한다. 옛 판 `[-0.205..0.125, ±0.16]`이면 bringup 패키지가 올라가지 않은 것이다.

Pi의 `~/.bashrc`가 다른 작업 공간을 먼저 불러오는지 본다(우리 Pi는 `~/waffle_mpx`). 그런 셸에서 `source <Pi 작업공간>/install/setup.bash`를 해도, 같은 이름의 옛 패키지가 앞에 온다. 그래서 bringup·위치 추정은 아래처럼 **새 tmux 세션에서 `bash -c`로** 띄운다.

## 3. 시작 전 체크리스트

- [ ] **경기장 지도가 있는지 본다.** 위치 추정은 미리 저장한 지도 위에서 AMCL로 위치를 잡는다. 지도가 없으면 G-1로 먼저 만든다.
- [ ] Pi kit 설정 `yawcomp_localization_kit/config/my_robot.env`를 만든다(`config/robot.env` 복사). `MAP`에 지도 YAML, `START_X/Y/YAW`에 출발 자세의 지도 위 좌표를 넣는다(`arena_p3`의 출발 자리는 `0.55 0.55 0`, 동쪽을 봄). `FOOTPRINT` 기본값 `-0.205 0.125 -0.16 0.16`은 옛 nav2 값이라 nav2.yaml의 지금 값과 다르니, 어느 쪽을 쓸지 정해 맞춘다.
- [ ] **로봇을 `START_X/Y/YAW` 자리에 놓고, 자리와 방향을 바닥에 테이프로 표시한다.** B단계 위치 추정의 초기 위치가 이 자세다. `maze.yaml` 좌표는 그 지도(`MAP`) 좌표다.
- [ ] 배터리를 확인하고, 팔 앞 0.4 m 안을 비운다. 팔 옆에 한 사람이 대기한다.
- [ ] 그리퍼가 닫혀 있는지 본다(E·H 단계의 카메라 jaw 마스크는 닫힌 그리퍼 기준이다). bringup은 그리퍼를 켜질 때 위치 그대로 잡는다.
- [ ] PC 저장소가 최신인지 본다: `git -C <PC 작업공간>/src pull --ff-only`. 새 커밋이 있으면 바뀐 패키지만 빌드한다.
- [ ] 다른 사람이 같은 도메인을 쓰지 않는지 본다. PC에서 `grep -l "ROS_DOMAIN_ID=<도메인>" /proc/[0-9]*/environ 2>/dev/null`의 출력이 없어야 한다. 같은 Wi-Fi의 다른 로봇·PC가 같은 번호를 쓰면 토픽이 섞인다.
- [ ] 시계: PC와 Pi 차이가 0.1 s 안이어야 한다(넘으면 PC에서 Pi의 TF `map→odom→base_footprint`를 못 쓴다). PC에서 잰다. 인터넷이 없는 망의 Pi는 재부팅하면 시계가 크게 틀린다. 우리 로봇은 PC chrony가 맞춘다.
  ```bash
  S="ssh -o ControlMaster=auto -o ControlPath=/tmp/ssh-clock-%r@%h -o ControlPersist=30 <Pi 사용자>@<Pi 호스트>"
  $S true     # 연결을 먼저 열어 둔다
  t0=$(date +%s.%N); tp=$($S date +%s.%N); t1=$(date +%s.%N)
  echo "Pi - PC = $(echo "$tp - ($t0 + $t1) / 2" | bc -l) s"
  ```
  새 ssh 연결로 재면 협상 시간(왕복 약 0.8 s) 대부분이 Pi `date` 앞에 몰려서 값이 약 0.4 s 크게 나온다. 2026-12-12 chrony가 1 ms 안으로 맞춘 상태에서 연결 재사용 없이 +0.41 s, 재사용하면 +0.009 s였다.

### 터미널 설정

Pi(셸마다):
```bash
export PI_WS=<Pi 작업공간> DOMAIN=<도메인> PC_IP=<PC 주소>
```
PC(터미널마다, `<PC 작업공간>`에서):
```bash
source src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=<도메인> ROS_STATIC_PEERS=<Pi 주소>
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/src/tools/dev/fastdds_peers.xml
```
정적 피어(`ROS_STATIC_PEERS`)는 양쪽 다 필요하다. Wi-Fi에서는 멀티캐스트 탐색이 자주 끊긴다.

### 상태기계 대시보드 (선택, D·H에서 씀)

PC 터미널 하나에서(위 PC 설정과 같은 도메인·피어):
```bash
python3 src/tools/dev/mission_dashboard.py --expect-domain <도메인>
# 브라우저: http://127.0.0.1:8765/   (다른 PC에서 보려면 ssh -L 8765:127.0.0.1:8765 <대시보드 PC>)
```
- 보여 주는 것
  - 상위 상태(IDLE·RUN·FAULT, 고장 코드와 뜻, 경고, 배터리)
  - 하위 상태(상태·단계·작업·대상·시도·물체 수·상태 줄)
  - 상태기계 그림, 지나간 전이 행 체크, 전이 기록 표
- 새 패키지는 필요 없다(rclpy와 표준 라이브러리, `logicat_interfaces`가 든 install). 127.0.0.1에서만 열린다.
- 버튼
  - 맨 위의 빨간 비상 정지 버튼: `/estop`(`std_msgs/Empty`)을 **확인 창 없이 즉시** 발행한다(5절 1).
  - `/hw/start`·`/hw/stop`(항상 보이는 큰 버튼)·`/hw/reset`(고장 해제, 비상 정지 풀기)·`/mission/reset`: 누를 때마다 확인 창이 뜬다.
  - 보기만 하려면 `--read-only`를 준다.
- 도메인이 `--expect-domain`과 다르면 빨간 경고가 뜬다. 기록은 `<PC 작업공간>/mission_events_<날짜>_<시각>.jsonl`에 남는다. 다시 띄워도 체크를 이어 가려면 `--append <그 파일>`을 준다.
- 대시보드를 못 쓸 때를 위해 5절 명령도 터미널에 띄워 둔다.

## 4. 단계

| 단계 | 하는 일 | 로봇이 움직이나 |
|---|---|---|
| A | Pi bringup | **팔이 준비 자세로 감** |
| B | Pi 위치 추정 | **바퀴가 약 1초 멈춤**(odom TF 끄기) |
| C | PC RViz로 위치 확인 | 아니오 |
| D | 하드웨어 감시 H1–H7 | 아니오 |
| E | `/detect` 단독 시험 | 아니오 |
| F | 집기·놓기 실행기 단독 시험 | **팔·그리퍼** |
| G | 지도, `maze.yaml` | 바퀴(지도 만들 때) |
| H | 미션 1회 | **바퀴·팔 전부** |

A–D는 미션을 띄우기 위한 기본이다. E–F는 미션 없이 부품을 하나씩 본다. G–H가 실제 미션이다.

### A. Pi bringup — 팔이 움직인다

Pi에서(위 터미널 설정을 한 셸):
```bash
tmux new-session -d -s bringup bash -c "source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash && \
  export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PC_IP && \
  ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware camera:=true \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_\$(date +%Y%m%d).log; exec bash"
tmux attach -t bringup        # 로그 보기. 빠져나올 때는 Ctrl+B, D (Ctrl+C 아님)
```
- `robot:=`는 붙이지 않는다(= team). 우리 로봇도 12-09부터 team 이다 (`mine`이면 밑동이 약 90° 돈다).
- 장치 경로는 Pi에서 `ls -l /dev/serial/by-id/`로 확인한다.

| 볼 것 | 정상 |
|---|---|
| 팔 | 접힌 자세에서 차체 앞쪽으로 들려 준비 자세(= 관측 자세)로 간다. 밑동은 돌지 않는다(1절) |
| `ros2 control list_controllers` | 6개 active |
| `/joint_states` | joint1–4가 `[0, −0.446, −1.072, 1.985]` 근처. 그리퍼 `gripper_left_joint`도 적는다(닫힘 ≈ −0.003) |
| PC에서 `ros2 topic list` | `/scan`, `/odom`, `/joint_states`, `/camera/color/image_raw/compressed`가 보인다 |

- 끌 때는 반드시 tmux 안에서 Ctrl+C를 누른다. 드라이버가 팔을 접고 토크를 끈다(약 5 s). kill이나 SIGTERM으로 끄면 팔 토크가 남는다.

### B. Pi 위치 추정

로봇을 테이프 자리(`START_X/Y/YAW`)에 두고 Pi에서:
```bash
tmux new-session -d -s localize bash -c "source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash && \
  export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PC_IP && cd $PI_WS/src/yawcomp_localization_kit && \
  ./run.sh -c config/my_robot.env check && \
  ./run.sh -c config/my_robot.env localize 2>&1 | tee -ia ~/localize_\$(date +%Y%m%d).log; exec bash"
tmux attach -t localize        # 로그 보기. 빠져나올 때는 Ctrl+B, D
```
- **처음 3 s 로봇을 건드리지 않는다**(자이로 영점).
- `check`는 아무것도 바꾸지 않고 패키지·지도·`/odom`·`/scan`·`/imu`를 본다. 실패하면 `localize`는 뜨지 않는다.
- `localize`는 먼저 바퀴 컨트롤러의 odom TF를 끈다(컨트롤러를 내렸다 올려서 바퀴가 약 1초 멈춘다). 그 뒤 `odom→base_footprint`는 imu_odom(바퀴 거리 + 자이로 회전, 50 Hz), `map→odom`은 AMCL(4 Hz)이 낸다. `/odom` 토픽은 그대로 나온다.
- 위치 추정은 미션 내내 켜 둔다. 끄면 바퀴 odom TF가 꺼진 채로 남아 `odom→base_footprint`가 없어진다. 다시 켜거나 bringup을 다시 켠다.
- 알려진 한계(2026-12-10 주행 검증): collision_monitor에는 감속 영역(TTC 1.2 s)만 있고 정지 영역이 없다. `scan_self_filter`가 몸 상자 + 2 cm 안의 점을 지워서 **범퍼에 닿은 장애물은 사라지고 로봇이 밀고 간다.** 이때 미션의 막힘 감지(`/cmd_vel` 0이 2 s)도 걸리지 않는다. LiDAR 높이보다 낮은 장애물은 보이지 않는다.
- kit은 팀원 로봇에서 아직 돌려 보지 않았다(kit README 5절).

### C. PC RViz로 위치 확인 — 움직이지 않음

- RViz를 띄우고 Fixed Frame을 `map`으로 둔다. `/map`, `/scan_filtered`, 로봇 모형을 켠다.
- 스캔이 지도 벽에 겹치면 정상이다. 어긋나 있으면 **2D Pose Estimate**로 실제 자리를 찍는다.
- 경기장이 180° 돌려도 같은 모양이라 AMCL이 반대편 자세에 붙을 수 있다. 로봇 모형이 실물과 같은 쪽을 보는지 눈으로 확인한다. Pi를 다시 켜면 AMCL은 `START_X/Y/YAW`로 돌아간다.

### D. 하드웨어 감시 H1–H7 — 움직이지 않음

```bash
ros2 launch logicat_mission real.launch.py hardware_only:=true
ros2 topic echo /hw/state        # 다른 터미널
```
- 감시 항목(H01–H06)이 모두 정상이어야 한다: 모터 응답, 과부하·과열, 카메라 프레임, 배터리, `/scan`·`/odom`·`/joint_states`·컨트롤러, `map → odom`, 시각 차.
- 비정상이 나오면 이유를 적고, 원인을 고친 뒤 다시 본다.
- 대시보드(3절)를 띄우면 H1–H7 칩으로 본다. 이때 하위 칸에 "planning_master 없음"이 나오는 것은 정상이다. 준비되지 않은 항목은 `/hw/start`를 거부한 이유(H2)로만 보인다.
- 확인이 끝나면 Ctrl+C로 끈다. H단계에서 미션을 따로 띄운다.

### E. `/detect` 단독 시험 — 움직이지 않음

`logicat_perception/README.md` "실물 단독 시험 순서" 0–5단계를 따른다.
0. **그리퍼를 닫아 둔다.** jaw 마스크는 닫힌 그리퍼 기준이다. 열려 있으면 jaw가 화면 가운데를 가리고 마스크도 맞지 않는다. `/joint_states`의 `gripper_left_joint`가 −0.003 근처인지 본다. 열려 있으면 F-1의 닫기 명령으로 닫는다(그리퍼만 움직임).
1. 토픽 이름과 해상도를 확인한다. 640 × 480이어야 jaw 마스크가 쓰인다.
2. **jaw 마스크가 자기 로봇에 맞는지 본다.** 마스크는 우리 로봇의 손목 D435로 만든 것이다. 브래킷 조립이 조금만 달라도 jaw가 다른 화소에 보인다. 어긋나면 `tools/make_jaw_mask.py`로 자기 마스크를 만든다(README 0단계).
3. **태그 크기를 잰다.** 검은 정사각형 바깥 한 변이다.
4. 바닥만 보이게 해서 `floor_valid`가 true인지 본다. 바닥까지 높이가 줄자로 잰 값과 ±2 cm 안이어야 한다.
5. 선 캔 1개, 다음으로 캔·병·팩 3종을 확인한다.
6. 함 태그 1개(30·31·32)를 읽는다. 거리가 ±3 cm 안이어야 한다.

잰 값은 매개변수 파일 사본에 넣는다. 저장소 밖에 두고 H단계에서 그대로 쓴다.
```bash
cp src/logicat_mission/config/real_detect.example.yaml ~/real_detect.yaml     # tag_size, jaw_mask
```

### F. 집기·놓기 실행기 단독 시험 — 팔·그리퍼

`logicat_executor/README.md` "실물 단독 시험 순서" 0–5단계를 따른다. 실행기는 느린 설정으로 띄운다.
```bash
ros2 run logicat_executor ik_executor --ros-args \
  -p grip_open:=0.0215 -p move_time:=4.0 -p segment_time:=3.0 -p gripper_time:=1.5
```
1. 그리퍼만 열고 닫는다. 빈손으로 닫으면 −0.001 이하, 열면 0.020보다 커야 한다. 캔·병·팩을 손으로 넣고 닫아 각 값을 적는다.
2. 접근 자세까지만 보낸다(내려가지 않음). 예상 집게 끝은 x 0.12 m, 높이 0.139 m다. 2 cm 넘게 다르면 멈추고 기록한다.
3. 바닥 캔 1개를 집는다(x 0.19, y 0).
4. 함 높이에서 놓는다. 먼저 함 입구 높이를 재서 `bin_release_z`를 정한다.
5. 바닥에 내려놓는다(x 0.16).

- 멈출 때는 `send_goal` 터미널에서 Ctrl+C를 누른다. 목표가 취소되고 팔이 그 자리에 선다. 실행기 노드를 끄면 이미 보낸 한 구간은 끝까지 움직인다.
- 잰 값은 사본에 넣는다: `cp src/logicat_mission/config/real_executor.example.yaml ~/real_executor.yaml`(`bin_release_z`, 처음에는 느린 시간 값).

### G. 미로 지도와 `maze.yaml` — 바퀴가 움직인다

1. 지도가 없으면 만든다(B단계 전에, 경기장이 바뀌었을 때만). 위치 추정을 끄고 bringup만 켠 상태에서 한다.
   - PC에서 `ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false`를 켜고, 로봇을 천천히 몰아서 경기장 전체를 라이다로 훑는다. 주행 명령 `/cmd_vel`은 TwistStamped다.
   - `ros2 run nav2_map_server map_saver_cli -f <저장소>/maps/<이름>`으로 저장하고 Cartographer를 끈다. Pi `my_robot.env`의 `MAP`을 그 YAML로 바꾼다.
   - Cartographer를 켠 자리가 지도 원점이다. 그 자리에서 출발하면 `START_X/Y/YAW`는 `0 0 0`이다.
2. 그 지도 위에서 RViz로 좌표를 읽어 `maze.example.yaml` 사본을 채운다: `cp src/logicat_mission/config/maze.example.yaml ~/maze.yaml`.
   - `viewpoints`: 함까지 가는 길의 스캔 지점 `[x, y, yaw_deg, …]`. 마지막 지점은 함이 보이는 자리다.
   - `bin_poses`: 함 3개의 대략 중심과 놓을 때 바라볼 방향 `[x, y, yaw_deg] × 3`.
   - `home_pose`(선택): 없으면 미션 시작 자세를 쓴다.
   - 값이 없는 키는 주석으로 둔다. 빈 목록 `[]`을 쓰면 노드가 시작하지 않는다.

### H. 미션 1회 — 바퀴·팔 전부

준비:
- [ ] 그리퍼가 닫혀 있다(`/joint_states` `gripper_left_joint` ≈ −0.003). 미션은 관측 전에 그리퍼를 닫지 않는다. 열려 있으면 실행기 `send_goal`로 닫는다(F-1 명령).
- [ ] 처음에는 물체 1개, 함 1개로 시작한다. 잘 되면 3개로 늘린다.
- [ ] 대시보드의 빨간 비상 정지 버튼이 보이는지 확인하고, 5절 명령도 터미널에 미리 띄워 둔다.

```bash
ros2 launch logicat_mission real.launch.py maze:=$HOME/maze.yaml \
  detect_params:=$HOME/real_detect.yaml executor_params:=$HOME/real_executor.yaml
ros2 service call /hw/start std_srvs/srv/Trigger           # 감시 항목이 모두 정상일 때만 RUN
ros2 topic echo /mission/state --field state_line           # 상태 보기
```
- `/detect`·`/execute_pick`·`/execute_place` 서버가 같이 뜬다. 매개변수 파일은 빼도 된다(그때는 예시 파일과 같은 기본값).
- 대시보드(3절)는 미션을 띄운 뒤 같은 도메인에서 띄운다. **"시작" 버튼이 `/hw/start`다. 누르면 로봇이 바로 움직인다.**
- 리셋: `ros2 service call /mission/reset std_srvs/srv/Trigger`. 고장(FAULT) 상태면 `/hw/reset`.

## 5. 비상 정지

위에서부터 차례로 쓴다.

1. **PC에서 `/estop`**: 대시보드의 빨간 비상 정지 버튼, 또는 `ros2 topic pub --once /estop std_msgs/msg/Empty`. 하드웨어 상태기계가 FAULT(H07)로 간다. Nav2·팔·실행기·`/detect`의 모든 액션 목표를 취소하고, 바퀴 컨트롤러를 끈다. 팔은 그 자리에서 버틴다. 원인을 치운 뒤 `/hw/reset`(대시보드의 고장 해제 버튼)을 부르면 바퀴 컨트롤러가 다시 켜진다.
   - 덜 급할 때 미션만 멈추려면 `ros2 service call /hw/stop std_srvs/srv/Trigger`(RUN → IDLE).
2. PC가 안 될 때의 예비 수단으로, Pi에서 바퀴를 세운다: `LOGICAT_DOMAIN=$DOMAIN PC_IP=$PC_IP LOGICAT_WS=$PI_WS bash $PI_WS/src/tools/dev/real_estop.sh`. Nav2 목표(`navigate_to_pose`·`follow_path`·`backup`·`spin`·`drive_on_heading` 등)를 모두 취소하고, 8 s 안에 끝난다. 미션이 살아 있으면 새 목표를 보내므로 1을 먼저 한다.
3. 팔: F단계라면 `send_goal` 터미널에서 Ctrl+C.
4. 그래도 안 되면 팔을 손으로 받친 채 bringup tmux에서 Ctrl+C. 토크가 꺼져 팔이 떨어지니 먼저 받친다. 그래도 안 되면 전원 스위치를 끈다.

## 6. 재서 적을 값

| 값 | 어디서 재나 | 넣을 곳 |
|---|---|---|
| 태그 한 변 `tag_size` | E-3, 자 | `~/real_detect.yaml` (`real_detect.example.yaml`, 지금 0.10 임시) |
| 손목 카메라 jaw 마스크 | E-2, 저장 영상 | `~/real_detect.yaml` `jaw_mask` (자기 로봇 마스크) |
| 바닥까지 카메라 높이 | E-4, 줄자 | 확인용(±2 cm) |
| 빈손 닫힘·열림 위치 | F-1, `/joint_states` | 확인용: mission `grip.*`, 실행기 `grip_*`와 맞는지 |
| 캔·병·팩 쥔 위치 | F-1·F-3 | 확인용: 모두 −0.001보다 크고 0.020(`grip.open_threshold`)보다 작아야 함 |
| 접근 자세 집게 끝 위치 | F-2, 자 | IK 팔 길이·영점(sim 값) 확인. 2 cm 넘게 다르면 실행기 담당에게 |
| 함 입구 높이 → `bin_release_z` | F-4, 자 | `~/real_executor.yaml` (지금 0.25 임시, x 0.25에서 0.27 이하) |
| 운반 자세에서 쥔 물체 앞 끝 | H, 자 | footprint 앞 0.100 m를 넘으면 운반 자세를 당기거나 footprint를 늘린다(D16) |
| `viewpoints`·`bin_poses` | G, RViz | `~/maze.yaml` |

저장소에 넣을 값(예: 확정된 `tag_size`)은 시험이 끝난 뒤 팀과 정해서 커밋한다.

## 7. 알고 들어갈 위험

- IK 팔 길이·영점(TOOL 0.112)과 `PICK_VIEW_POSE`는 sim 값이다. 그래서 F-2가 중요하다.
- 물체가 함에 들어갔는지(F31)는 실행기가 보지 않는다. 눈으로 본다. 그리퍼 쥐는 힘(`gripper_goal_current`)은 아직 실행기에 넣지 않았다.
- 가짜 세계에서 한 번도 지나가지 않은 상태기계 경로가 있다: 함 태그 다시 보기 S17, 재질 다시 읽기 L10, 놓기 실패 뒤 다른 방향 L11, 벽 앞 곧게 이동, 도착 뒤 회전용 목표 이동. 실물에서 처음 나올 수 있다.
- Pi에서는 미션을 띄우지 않는다. 미션은 PC에서 돌린다.

## 8. 끝낼 때

1. PC 미션(Ctrl+C) → Pi 위치 추정(`tmux attach -t localize`, Ctrl+C) → Pi bringup(`tmux attach -t bringup`, Ctrl+C, 팔이 접히는지 본다) 순서로 끈다.
2. Pi OS 종료는 sudo 암호가 필요하므로 사람이 직접 한다.
3. 결과와 잰 값을 기록하고, 저장소에 넣을 값은 작업 브랜치에 커밋한다(main 직접 커밋 금지).
