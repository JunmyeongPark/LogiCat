# 실물 미션 띄우는 순서 (짧은 판)

작성 2026-12-07 (S1), 2026-12-08 팀원 로봇용으로 고침, 2026-12-10 위치 추정을 Pi의 AMCL(yawcomp_localization_kit)로 바꿈. 미션을 실물에서 돌리는 데 필요한 순서만 모았습니다. **아직 실물에서 이 순서대로 돌려 보지 않았습니다.**

- 처음 하는 팀원은 [real-robot-test-guide.md](real-robot-test-guide.md)부터 보세요. 거기에 robot 값 고르기, Pi에 코드 올리기, 단계별 통과 기준, 잴 값, 비상 정지가 있습니다.
- 역할: Pi = bringup·위치 추정([yawcomp_localization_kit](../yawcomp_localization_kit/README.md): 지도 서버·AMCL·imu_odom·collision_monitor), PC = RViz·미션·`/detect`·control. 주행 중에는 Nav2 스택도 Cartographer도 띄우지 않습니다(`logicat_mission/launch/real.launch.py`).
- `<...>`는 자기 값으로 바꿉니다(가이드 0절 표). `<도메인>`은 로봇마다 다른 ROS 도메인 번호입니다.

## 0. 시작 전

- 그 도메인을 PC에서 다른 프로세스가 쓰지 않는지 봅니다.
  ```bash
  grep -l "ROS_DOMAIN_ID=<도메인>" /proc/[0-9]*/environ 2>/dev/null
  ```
- 시계: PC와 Pi 차이가 0.1 s를 넘으면 PC에서 Pi의 TF(`map→odom→base_footprint`)를 못 씁니다. 양쪽에서 `chronyc tracking | grep "System time"`(또는 가이드 3절의 한 줄 명령).
- Pi에는 bringup·description·hardware 패키지와 `tools/`, `yawcomp_localization_kit/`, `maps/`가 이 브랜치 판이어야 합니다. 올리고 빌드하는 법은 가이드 2절에 있습니다. Pi `<Pi 작업공간>/src`가 git이 아닌 복사본이면, 덮기 전에 Pi에만 있는 변경이 없는지 `rsync -n -c -i`로 비교합니다.
- Pi 위치 추정 설정(처음 한 번, kit README 3-2): Nav2 AMCL·지도 서버·collision_monitor apt 패키지를 깔고 `config/robot.env`를 `config/my_robot.env`로 복사해 고칩니다.
  - `MAP`: 경기장 지도 YAML(예: `maps/arena_p3.yaml`). **없으면 위치 추정이 시작하지 않습니다.**
  - `START_X/Y/YAW`: 출발 자세의 그 지도 위 좌표(AMCL 초기 위치). `arena_p3`의 출발 자리는 `0.55 0.55 0`(동쪽을 봄)입니다.
  - `FOOTPRINT`: kit 기본값 `-0.205 0.125 -0.16 0.16`은 옛 nav2 값입니다. `nav2.yaml`의 지금 값 `[[-0.210,-0.158],[0.100,-0.158],[0.100,0.158],[-0.210,0.158]]`과 다르니, 어느 쪽을 쓸지 정해 맞춥니다.

## 1. 터미널 설정

Pi 터미널. `.bashrc`가 다른 작업 공간을 먼저 불러올 수 있으므로 LogiCat을 직접 불러옵니다.
```bash
export PI_WS=<Pi 작업공간> DOMAIN=<도메인> PC_IP=<PC 주소>
source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash
export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PC_IP
```
PC 터미널(`<PC 작업공간>`에서. 저장소는 그 아래 `src/`):
```bash
source src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=<도메인> ROS_STATIC_PEERS=<Pi 주소>    # mDNS가 되면 $(getent hosts <Pi 호스트>.local | awk '{print $1}')
export FASTDDS_DEFAULT_PROFILES_FILE=$PWD/src/tools/dev/fastdds_peers.xml
```
정적 피어는 양쪽 다 필요합니다(Wi-Fi에서 멀티캐스트 탐색이 끊김).

## 2. 순서

| # | 어디 | 명령 | 확인 |
|---|---|---|---|
| ① | Pi | **새 tmux 세션에서** bringup (아래) | `ros2 control list_controllers`에 6개 active. 팔이 준비 자세(= 관측 자세)로 감 |
| ② | Pi | **로봇을 출발 자리에 두고** 위치 추정 (아래) | 처음 3 s 건드리지 않음(자이로 영점). RViz(Fixed Frame `map`)에서 스캔이 지도 벽에 맞음 |
| ③ | PC | `ros2 launch logicat_mission real.launch.py hardware_only:=true` | H1–H7 하드웨어 감시만. 아무것도 움직이지 않음 |
| ④ | PC | `ros2 launch logicat_mission real.launch.py maze:=<maze.yaml>` | **로봇이 움직임: 시작마다 승인.** `/detect`·`/execute_pick`·`/execute_place` 서버가 같이 뜸 |

① Pi bringup. 기존 셸이 아니라 새 tmux 세션에서 `bash -c`로 띄웁니다(1절 Pi 설정을 한 셸에서):
```bash
tmux new-session -d -s bringup bash -c "source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash && \
  export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PC_IP && \
  ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware camera:=true \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_\$(date +%Y%m%d).log; exec bash"
```
- **`robot` 인자: 모든 로봇이 위 명령 그대로 씁니다(생략 = `robot:=team`). 우리 로봇(windforce08-rbp4)도 2026-12-07 텔레옵 때 모터 영점이 팀 로봇과 같아져서 12-09부터 `robot:=team`입니다. `robot:=mine`을 붙이면 팔이 켜지자마자 옆으로 약 90° 돕니다.**
  - `team`: joint1 모터가 90° 돌아가 조립되었고 joint4 혼이 한 칸 어긋난 로봇입니다. 보정은 joint1 +π/2, joint4 −0.733입니다.
  - `mine`: 공식 조립이라 보정이 0입니다. 지금 이 값을 쓰는 로봇은 없습니다(12-08까지 우리 로봇). joint3 하한은 2026-12-07부터 두 값 모두 −1.08입니다(주행·관측 자세 −1.072가 들어감).
  - `/joint_states`로는 틀린 것을 알 수 없습니다(보정이 같이 빠져서 목표값 근처로 나옴). 확인은 눈으로 합니다. 가이드 1절을 보세요.
- `camera:=true`: `/detect` 서버(logicat_perception)가 손목 D435 영상을 씁니다. 카메라 이름 `camera` 기준 토픽은 `/camera/color/image_raw/compressed`, `/camera/aligned_depth_to_color/image_raw/compressedDepth`, `/camera/color/camera_info`입니다. 함 태그 크기 `tag_size`는 0.10 m 임시값입니다(실측 필요).

② Pi 위치 추정(새 tmux 세션):
```bash
tmux new-session -d -s localize bash -c "source /opt/ros/lyrical/setup.bash && source $PI_WS/install/setup.bash && \
  export ROS_DOMAIN_ID=$DOMAIN ROS_STATIC_PEERS=$PC_IP && cd $PI_WS/src/yawcomp_localization_kit && \
  ./run.sh -c config/my_robot.env check && \
  ./run.sh -c config/my_robot.env localize 2>&1 | tee -ia ~/localize_\$(date +%Y%m%d).log; exec bash"
```
- `check`는 아무것도 바꾸지 않고 패키지·지도·`/odom`·`/scan`·`/imu`를 봅니다. 실패하면 `localize`는 뜨지 않습니다.
- `localize`는 먼저 바퀴 컨트롤러의 odom TF를 끕니다(컨트롤러를 내렸다 올려서 **바퀴가 약 1초 멈춤**). 그 뒤 `odom→base_footprint`는 imu_odom(바퀴 거리 + 자이로 회전, 50 Hz), `map→odom`은 AMCL(4 Hz)이 냅니다. `/odom` 토픽은 그대로 나옵니다.
- 위치가 어긋나 있으면 PC RViz의 **2D Pose Estimate**로 맞춥니다. Pi를 다시 켜면 AMCL은 `START_X/Y/YAW`로 돌아갑니다. 경기장이 180° 돌려도 같은 모양이라 반대편 자세에 붙을 수 있으니 눈으로 확인합니다.
- 미로 좌표(`maze.yaml`)는 이 지도(`MAP`) 좌표입니다. Cartographer 원점 기준이 아닙니다.
- 알려진 한계(2026-12-10 주행 검증): collision_monitor에는 감속 영역(TTC 1.2 s)만 있고 정지 영역이 없습니다. `scan_self_filter`가 몸 상자 + 2 cm 안의 점을 지워서, **범퍼에 닿은 장애물은 사라지고 로봇이 밀고 갑니다**. 이때 미션의 막힘 감지(`/cmd_vel` 0이 2 s)도 걸리지 않습니다. LiDAR 높이보다 낮은 장애물은 아예 보이지 않습니다.
- kit은 팀원 로봇에서 아직 돌려 보지 않았습니다(kit README 5절).

④ 미션:
- `maze:=`에는 `logicat_mission/config/maze.example.yaml`의 사본에 미로 지도 위 값을 채워서 줍니다: 탐색 지점 `viewpoints`, 함 대략 위치 `bin_poses`, 필요하면 `home_pose`. 없으면 탐색 지점 없이 frontier 탐색만 합니다.
- `/detect`·실행기 매개변수는 `detect_params:=`·`executor_params:=`로 줍니다. 틀은 `logicat_mission/config/real_detect.example.yaml`(`tag_size` 등)과 `real_executor.example.yaml`(`bin_release_z` 등)입니다. 저장소 밖에 복사해서 고칩니다.
- 실행기에는 기본으로 `grip_open` 0.0215, `grip_closed` −0.003, `empty_margin` 0.002를 줍니다(미션 `grip.*`와 맞춤). 실행기 자체 기본 `grip_open` 0.019는 미션 `open_threshold` 0.020보다 작습니다. 그러면 열어도 '쥐고 있음'으로 보입니다.
- `logicat_perception`·`logicat_executor`가 설치돼 있지 않으면 그 서버는 건너뛰고 경고만 냅니다. `start_detect:=false`·`start_executor:=false`로 끌 수도 있습니다.
- 시작 전에 그리퍼가 닫혀 있어야 합니다(`/detect` jaw 마스크 기준). 미션은 관측 전에 그리퍼를 닫지 않습니다.
- 미션 상태: `ros2 topic echo /mission/state --field state_line`. 리셋: `ros2 service call /mission/reset std_srvs/srv/Trigger`.

## 3. 멈추기와 끄기

비상 정지:
1. PC `ros2 topic pub --once /estop std_msgs/msg/Empty`: FAULT(H07). 모든 액션 목표를 취소하고 바퀴 컨트롤러를 끕니다. 풀 때는 `/hw/reset`입니다.
2. PC가 안 되면 Pi `LOGICAT_DOMAIN=$DOMAIN PC_IP=$PC_IP LOGICAT_WS=$PI_WS bash $PI_WS/src/tools/dev/real_estop.sh`. Nav2 목표를 모두 취소합니다(`follow_path`·`backup`·`spin`·`drive_on_heading` 포함). 세 변수를 빼면 우리 로봇 값(도메인 31)이 들어갑니다.

끄는 순서:
1. PC 미션: Ctrl+C.
2. Pi 위치 추정: `tmux attach -t localize` 뒤 Ctrl+C. 꺼도 바퀴 odom TF는 꺼진 채로 남습니다. 다시 주행하려면 위치 추정을 다시 켜거나 bringup을 다시 켭니다.
3. Pi bringup: `tmux attach -t bringup` 뒤 **Ctrl+C만** 씁니다. SIGTERM·kill이면 팔 토크가 남습니다. 팔이 접힌 자세로 접히는지 봅니다.
4. Pi OS 종료는 sudo 암호가 필요하므로 사람이 직접 합니다.

## 4. 로봇마다 정할 값 (미로·실물이 있어야 정함)

| 값 | 파일 | 필요한 것 |
|---|---|---|
| `viewpoints` | maze.yaml | 미로 지도, 함까지 가는 길의 스캔 지점(마지막은 함이 보이는 자리) |
| `bin_poses` | maze.yaml | 함 3개 중심의 대략 좌표와 놓을 때 바라볼 방향 |
| `home_pose` | maze.yaml (선택) | 없으면 미션 시작 자세 |
| AprilTag `tag_size` | real_detect.yaml | 함 태그 한 변 실측(지금 0.10 m 임시) |
| jaw 마스크 `jaw_mask` | real_detect.yaml | 손목 카메라 조립이 우리 로봇과 다르면 자기 마스크(`tools/make_jaw_mask.py`) |
| 함 입구 높이 `bin_release_z` | real_executor.yaml | 함 입구 가운데 높이 실측(지금 0.25 m 미확인). x 0.25 m에서 놓을 수 있는 높이는 0.27 m까지입니다. 넘으면 실행기가 놓을 점을 로봇 쪽으로 최대 8 cm 당깁니다(함 앞 테두리에 걸릴 수 있음, `logicat_executor/README.md`) |
| `grip.open_threshold` | mission.yaml | 실제 물체 3종을 쥐었을 때 `gripper_left_joint` 값(지금 0.020은 계산값) |

## 우리 로봇 메모 (windforce08-rbp4, 팀원은 읽지 않아도 됨)

- 값: `robot:=team`(12-09부터, 그 전 `mine`), 도메인 31, Pi `windforce08@windforce08-rbp4.local`. 12-12부터 전용망(ROBOT_LAN): Pi 192.168.50.100, PC 192.168.50.10 고정. 그 전 학원 Wi-Fi: Pi 10.2.150.253(12-07), PC 10.2.150.180. Pi 작업 공간 `~/LogiCat`, PC 작업 공간 `~/GIT/LogiCat`.
- Pi `~/LogiCat/src`는 git이 아닌 복사본입니다. 12-07 21:50에 07e77e4 판의 bringup·description·hardware·tools를 rsync하고 빌드했습니다. 그 전에는 nav2 footprint가 옛 값 `[-0.205..0.125, ±0.16]`이었습니다. 백업은 Pi `~/LogiCat_src_backup_20261207_2058.tar.gz`입니다.
- Pi `~/.bashrc` 118행이 `~/waffle_mpx`를 먼저 불러옵니다. 그래서 bringup은 새 tmux 세션에서 `bash -c`로 띄웁니다.
- 더 자세한 설명은 저장소 밖 문서 `~/Desktop/LogiCat_docs/docs/자율주행_실행가이드.md`(우리 PC에만 있음)에 있습니다.
