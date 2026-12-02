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

실물 실행 명령과 설정은 [자율주행 실행 가이드](docs/자율주행_실행가이드.md)에 모았습니다.
- 터미널 설정과 주소, 시계 확인
- bringup, 녹화, Cartographer, Nav2, 탐색·목표·경유점 주행, 멈추기와 종료
- 설정 값과 문제 해결

```bash
# Pi: bringup (팔이 주행 자세로 움직임. 하드웨어 없이 제어 구성만 볼 때는 mode:=mock)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```
