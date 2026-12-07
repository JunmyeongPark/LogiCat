# 실물 미션 띄우는 순서 (짧은 판)

작성 2026-12-07 (S1). 자세한 설명은 `~/Desktop/LogiCat_docs/docs/자율주행_실행가이드.md`에 있습니다. 이 문서는 미션을 실물에서 돌리는 데 필요한 순서만 모았습니다. **아직 실물에서 이 순서대로 돌려 보지 않았습니다.**

역할: Pi = bringup·Nav2, PC = Cartographer·RViz·미션·`/detect`·집기/놓기 실행기.

2026-12-08 실물 시험 체크리스트(단계별 통과 기준·잴 값·위험): [real-robot-test-guide-2026-12-08.md](real-robot-test-guide-2026-12-08.md). 실행기 IK 관절 한계는 473cce0에서 team·mine이 겹치는 구간으로 맞췄습니다(joint4 상한 2.042).

## 0. 시작 전

- ROS 도메인은 **31만** 씁니다. PC에서 31을 쓰는 다른 프로세스가 없는지 봅니다.
  ```bash
  grep -l "ROS_DOMAIN_ID=31" /proc/[0-9]*/environ 2>/dev/null
  ```
- 시계: PC와 Pi 차이가 0.1 s를 넘으면 Cartographer·Nav2가 실패합니다. 양쪽에서 `chronyc tracking | grep "System time"`.
- Pi `~/LogiCat/src`는 git이 아닌 복사본입니다. 덮기 전에 Pi에만 있는 변경이 없는지 비교하고(`rsync -n -c -i`), rsync로 맞춘 뒤 바뀐 패키지만 빌드합니다.
  - 12-07 기준 Pi `turtlebot3_manipulation_bringup/config/nav2.yaml` footprint가 옛 값 `[-0.205..0.125, ±0.16]`입니다. PC 값 `[[-0.210,-0.158],[0.100,-0.158],[0.100,0.158],[-0.210,0.158]]`로 맞춥니다(local·global 둘 다).

## 1. 터미널 설정

Pi 터미널(`.bashrc`가 옛 `~/waffle_mpx`를 먼저 불러오므로 LogiCat을 직접 불러옴):
```bash
source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=<PC 주소>
```
PC 터미널(`~/GIT/LogiCat`):
```bash
source src/tools/lyrical_env.bash && source install/setup.bash
export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=$(getent hosts windforce08-rbp4.local | awk '{print $1}')
export FASTDDS_DEFAULT_PROFILES_FILE=~/GIT/LogiCat/src/tools/dev/fastdds_peers.xml
```
정적 피어는 양쪽 다 필요합니다(Wi-Fi에서 멀티캐스트 탐색이 끊김).

## 2. 순서

| # | 어디 | 명령 | 확인 |
|---|---|---|---|
| ① | Pi | **새 tmux 세션에서** bringup (아래) | `ros2 control list_controllers`에 6개 active. 팔이 주행 자세(= 관측 자세)로 감 |
| ② | PC | `ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false` | 지도 원점 = 지금 로봇 자세. 미로 좌표(`maze.yaml`)도 이 원점 기준 |
| ③ | Pi | Nav2 (아래) | "Managed nodes are active" (20–45 s) |
| ④ | PC | `ros2 launch logicat_mission real.launch.py hardware_only:=true` | H1–H7 하드웨어 감시만. 아무것도 움직이지 않음 |
| ⑤ | PC | `ros2 launch logicat_mission real.launch.py maze:=<maze.yaml>` | **로봇이 움직임: 시작마다 승인.** `/detect`·`/execute_pick`·`/execute_place` 서버가 같이 뜸 |

① Pi bringup — 기존 셸이 아니라 새 tmux 세션에서 `bash -c`로 띄웁니다:
```bash
tmux new-session -d -s bringup bash -c "source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash && \
  export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=<PC 주소> && \
  ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware robot:=mine camera:=true \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_\$(date +%Y%m%d).log; exec bash"
```
- `robot:=mine`: 이 로봇(windforce08-rbp4)은 공식 조립이라 관절 영점 보정이 0입니다. 빼면 기본값 `team`(팀원 로봇)의 보정 joint1 +π/2·joint4 −0.733이 들어가서 팔이 90° 틀어진 자세로 갑니다. mine의 joint3 하한은 2026-12-07부터 −1.08입니다(주행·관측 자세 −1.072가 들어감).
- `camera:=true`: `/detect` 서버(logicat_perception)가 손목 D435 영상을 씁니다. 카메라 이름 `camera` 기준 토픽: `/camera/color/image_raw/compressed`, `/camera/aligned_depth_to_color/image_raw/compressedDepth`, `/camera/color/camera_info`. 함 태그 크기 `tag_size`는 0.10 m 임시값입니다(실측 필요).

③ Pi Nav2:
```bash
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py \
  start_cartographer:=false start_nav2:=true start_explore:=false \
  max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false
```
- 미션은 후진에 Nav2 `/backup`(후진 RETREAT, 회전 여유)과 `/drive_on_heading`, `/spin`을 직접 부릅니다. `backup:=false`는 행동 트리의 BackUp 복구만 빼는 것인지 실물 시험 전에 확인합니다(미확인).

⑤ 미션:
- `maze:=`에는 `logicat_mission/config/maze.example.yaml`을 복사해 미로 지도 위 값(탐색 지점 `viewpoints`, 함 대략 위치 `bin_poses`, 필요하면 `home_pose`)을 채운 파일을 줍니다. 없으면 탐색 지점 없이 frontier 탐색만 합니다.
- 실행기에는 기본으로 `grip_open` 0.0215, `grip_closed` −0.003, `empty_margin` 0.002를 줍니다(미션 `grip.*`와 맞춤; 실행기 자체 기본 `grip_open` 0.019는 미션 `open_threshold` 0.020보다 작아서 열어도 '쥐고 있음'으로 보임).
- `logicat_perception`·`logicat_executor`가 설치돼 있지 않으면 그 서버는 건너뛰고 경고만 냅니다. `start_detect:=false`·`start_executor:=false`로 끌 수도 있고, 매개변수 파일은 `detect_params:=`·`executor_params:=`로 줍니다.
- 미션 상태: `ros2 topic echo /mission/state --field state_line`. 리셋: `ros2 service call /mission/reset std_srvs/srv/Trigger`.

## 3. 끄기

1. PC 미션: Ctrl+C.
2. Pi Nav2: Ctrl+C. 급할 때는 Pi에서 `bash ~/LogiCat/src/tools/dev/real_estop.sh`(Nav2 목표 취소, 바퀴 정지).
3. Pi bringup: `tmux attach -t bringup` 뒤 **Ctrl+C만** 씁니다. SIGTERM·kill이면 팔 토크가 남습니다. 팔이 접힌 자세로 접히는지 봅니다.
4. PC Cartographer: Ctrl+C. Pi OS 종료는 sudo 암호가 필요하므로 사람이 직접 합니다.

## 4. 아직 정하지 않은 값 (미로가 있어야 정함)

| 값 | 파일 | 필요한 것 |
|---|---|---|
| `viewpoints` | maze.yaml | 미로 지도, 함까지 가는 길의 스캔 지점(마지막은 함이 보이는 자리) |
| `bin_poses` | maze.yaml | 함 3개 중심의 대략 좌표와 놓을 때 바라볼 방향 |
| `home_pose` | maze.yaml (선택) | 없으면 미션 시작 자세 |
| AprilTag `tag_size` | logicat_perception 매개변수 | 함 태그 한 변 실측(지금 0.10 m 임시) |
| 함 입구 높이 `bin_release_z` | logicat_executor 매개변수 | 함 입구 가운데 높이 실측(지금 0.25 m 미확인). x 0.25 m에서 놓을 수 있는 높이는 0.27 m까지이고, 넘으면 실행기가 놓을 점을 로봇 쪽으로 최대 8 cm 당김(함 앞 테두리에 걸릴 수 있음, `logicat_executor/README.md`) |
| `grip.open_threshold` | mission.yaml | 실제 물체 3종을 쥐었을 때 `gripper_left_joint` 값(지금 0.020은 계산값) |
