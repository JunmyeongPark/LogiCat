# Waffle MPX · ROS 2 Lyrical

TurtleBot3 Waffle Pi에 OpenMANIPULATOR-X, LDS-03(COIN-D4), 전방 RealSense D435를 장착하는 구성입니다. 실물과 Isaac Sim 모두 같은 ros2_control 컨트롤러, 관절 이름, 로봇 모델을 사용합니다. 출력할 카메라 선반과 조립 방법은 [마운트 설계](design/README.md)에 있습니다.

[강화학습·모방학습·Hugging Face VLA 실습](learning/README.md)에는 공개 시연과 웹 이미지로 학습한 모델을 Isaac에서 검증하는 예제가 있습니다. [색상 지시 및 배치별 집기·놓기 시험](learning/README.md#지시한-물체-집어-놓기-평가)은 물체의 물리 상태로 성공률을 계산합니다. [Isaac ROS GPU 실습](isaac_ros/README.md)에는 D435용 cuVSLAM·nvblox·영상 처리와 OpenMANIPULATOR-X용 cuMotion·cuRobo 실행 방법이 있습니다. [색상 시연을 추가한 재학습 예제](learning/color-pick-place.md)는 시연 생성부터 미학습 위치 평가까지 재현합니다.

[13강 · ReAct와 Tool Use](lessons/13-react/)에서는 Qwen으로 한국어 지시를 해석하고, Isaac Sim에서 시각·언어 모델로 촬영 여부를 결정합니다. Waffle VLA로 지정 색상의 블록을 옮기고 휠 피드백으로 차체도 전진시킵니다. 실행 코드, 녹화 영상, 터미널 캡처와 관측 로그를 함께 제공합니다.

## 설치와 실습 순서

1. [장치별 설치와 첫 실행](docs/install.md)에서 저장소를 클론하고 ROS 패키지 12개를 빌드합니다. 먼저 mock에서 팔을 움직여 제어 구성을 확인할 수 있습니다.
2. [패키지 목록](docs/packages.md)에서 동봉한 ROS 패키지, 외부 의존성, GPU 선택 패키지 42개와 Python 환경을 확인합니다.
3. [배포 체크포인트로 색상 집기 평가](docs/install.md#6-배포-체크포인트로-색상-집기-평가)를 실행하면 같은 배치에서 빨강·파랑 지시를 번갈아 시험합니다. Isaac Sim 6.1에서 미학습 위치 8회 모두 목표에 놓았고, 실물 조립·파지 성능은 별도 검증 대상입니다.

![와플과 OpenMANIPULATOR-X, 전방 D435 조립 모델](design/assembled-waffle.png)

## 배치와 설치

| 장치 | 환경 | 실행 기능 |
|---|---|---|
| Raspberry Pi | Ubuntu Server **26.04 LTS arm64**, ROS 2 Lyrical | OpenCR, 바퀴·팔·그리퍼 제어, LDS-03, USB 3 D435, 로봇 TF |
| 제어 PC | ROS 2 Lyrical | 키보드 텔레옵, Cartographer, Nav2, MoveIt 2, RViz |
| NVIDIA GPU PC | Isaac Sim **6.1.0**, Python 3.12와 호환되는 Lyrical 환경 | 시뮬레이션과 Isaac ROS 5 영상 처리 |
| Isaac Lab 환경 | Isaac Lab 3.0 | Waffle USD를 articulation으로 불러와 Newton MJWarp로 제어 |

Pi 이미지를 굽고 SSH와 네트워크를 구성한 뒤 Ubuntu 공식 ROS 저장소를 등록합니다. 로봇의 Pi 기종은 지정되지 않아 64비트 Ubuntu Server 26.04가 지원하는 보드를 전제로 했습니다. GPU PC 검증 환경은 Ubuntu 24.04의 NVIDIA Lyrical 배포 패키지입니다. [Lyrical 지원 플랫폼](https://docs.ros.org/en/lyrical/Installation.html) · [Ubuntu용 ROS 패키지 설치](https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html)

Pi와 제어 PC에서 이 저장소를 `~/waffle_mpx/src`에 클론하고 `~/waffle_mpx`에서 빌드합니다. 저장소 루트가 곧 colcon의 `src` 디렉터리이므로, 다른 위치(예: `~/waffle-mpx-lyrical`)에 클론하면 `rosdep install`에서 `given path 'src' does not exist` 오류가 납니다. 이미 다른 곳에 클론했다면 `mv ~/waffle-mpx-lyrical ~/waffle_mpx/src`로 옮긴 뒤 진행하세요.

```bash
sudo apt update
sudo apt install git ros-lyrical-ros-base ros-dev-tools
source /opt/ros/lyrical/setup.bash
mkdir -p ~/waffle_mpx
[ -d ~/waffle_mpx/src/.git ] || git clone https://github.com/SpartaPA/waffle-mpx-lyrical.git ~/waffle_mpx/src
cd ~/waffle_mpx
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then sudo rosdep init; fi
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
colcon build --symlink-install --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF
source src/tools/lyrical_env.bash
```

제어 PC에서 RViz와 MoveIt 시각화를 사용합니다. 이 저장소에는 LDS-03 드라이버, DYNAMIXEL SDK ROS 패키지, Isaac 토픽 하드웨어 플러그인이 포함돼 있습니다. GPU용 `isaac_ros_image_proc`는 Isaac ROS 5가 설치된 GPU PC에 필요합니다. 현재 PC에서는 시스템 관리자 권한 없이 설치한 Cartographer 의존성을 `~/waffle_mpx/.cartographer`에 두었습니다. **새 터미널마다** 아래 환경 파일을 읽으면 해당 라이브러리와 워크스페이스를 함께 찾습니다.

```bash
source ~/waffle_mpx/src/tools/lyrical_env.bash
export ROS_DOMAIN_ID=42
```

Pi와 제어 PC는 같은 도메인 번호와 DDS 통신이 가능한 네트워크를 사용합니다. 실물과 시뮬레이션을 동시에 켜면 각각 다른 도메인 번호를 사용합니다. 시뮬레이터·해당 제어 노드는 같은 번호여야 합니다.

## 실물 기동과 펌웨어

OpenCR은 USB 시리얼, LDS-03은 USB2LDS, D435는 Pi의 USB 3 포트에 연결합니다. 시리얼 권한은 `sudo usermod -aG dialout "$USER"` 후 다시 로그인해 적용합니다. 장치 경로는 `ls -l /dev/serial/by-id /dev/serial/by-path`로 확인합니다. D435의 USB 권한과 USB 3 연결은 librealsense 도구 `rs-enumerate-devices`로 확인할 수 있습니다.

OpenCR에는 **ROS 2용 turtlebot3_manipulation.opencr**이 필요합니다. 드라이버는 OpenCR ID 200에서 바퀴와 매니퓰레이터 연결 상태를 확인하고 기존 제어 테이블로 명령합니다. 두 USB 센서는 Pi가 읽으므로 이 구성에는 별도 펌웨어 소스 수정이 필요하지 않습니다. 기본 Waffle 펌웨어가 설치된 보드는 아래 공식 매뉴얼의 ROS 2 절에 따라 manipulation 이미지를 먼저 올립니다. 업데이트 후 팔이 초기 자세로 움직일 수 있습니다. [ROBOTIS 조립 및 OpenCR 업데이트 절차](https://emanual.robotis.com/docs/en/platform/turtlebot3/manipulation/) · [LDS-03 사양](https://emanual.robotis.com/docs/en/platform/turtlebot3/appendix_lds_03/)

```bash
# Pi에서 실행
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0          # 공식 조립 로봇 (기본 robot:=mine, 오프셋 0)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware robot:=team \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0          # 팀원 로봇
```

D435는 기본으로 손목 브라켓(`link5` → `wrist_bracket`, `project3_cameras:=true`)에 달리고, 차체에는 Pi 카메라가 붙습니다. 손목 구성의 관절 한계는 실물에서 잰 범위에 맞춰 joint1 ±1.52, joint4 −1.30~1.35 rad로 둡니다. 관절 영점 오프셋은 로봇마다 다르고, 실기 드라이버의 `joint_position_offsets`로 보정합니다. bringup 인자 `robot`으로 고릅니다(2026-12-07부터 기본값 `robot:=mine`). `robot:=team`(팀원 로봇)은 joint1 모터가 90° 돌아가 있고 joint4 혼이 볼트 구멍 한 칸(42°) 어긋나 있어 `π/2 0 0 −0.733`을 씁니다. `robot:=mine`은 공식대로 조립된 로봇이라 `0 0 0 0`입니다(2026-12-03 확인: 접힌 팔이 차체 앞뒤 방향, 관측 자세 손목 영상이 오프셋 없는 FK와 맞음). 그 밖의 값은 xacro가 에러로 멈춥니다. 조립이 다르면 갈 수 있는 범위도 다르므로 관절 상하한도 같은 인자로 고릅니다(URDF limit과 ros2_control min/max 모두). `team`은 12-02 실측 범위 기준 joint1 ±1.52, joint2 −1.79~1.57, joint3 −1.08~1.57, joint4 −0.567~2.083 rad이고, `mine`은 OMX 기본 범위에 joint3 하한만 −1.08로 넓혀 관측 자세 joint3 −1.072에 갈 수 있습니다. 같은 인자로 `team`만 바퀴 명령·엔코더 부호를 뒤집고(`wheels_reversed`), 손으로 잰 그리퍼 tick(열림 1586, 닫힘 3223)은 `mine`에서만 씁니다. `tools/camera_pose.py`, `tools/calibrate_zero.py`도 같은 `--robot` 인자를 받습니다. 관측 자세 등 관절값은 URDF 기하 기준이라 두 로봇에서 같습니다. 예전 전면 마운트는 `project3_cameras:=false`로 쓰며, 이때 `camera_mount_xyz:="0.1061547 0 0.065"`와 `camera_mount_rpy:="0 0 0"`가 기본값입니다. 실기에서는 RealSense 드라이버가 카메라 내부 보정 TF를 발행합니다. 시뮬레이션은 URDF의 공칭 광학 프레임을 사용합니다.

## 주행과 조작

아래 명령은 각각 별도 터미널에서 실행합니다. 모의 제어만 확인할 때는 먼저 `ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock`를 사용합니다.

| 목적 | 실행 명령 |
|---|---|
| 키보드 텔레옵 | `ros2 run turtlebot3_manipulation_bringup teleop` |
| Xbox 컨트롤러 텔레옵 (블루투스, LB 누른 채 왼쪽 스틱) | `ros2 launch turtlebot3_manipulation_bringup xbox_teleop.launch.py` |
| MoveIt 경로 계획·실행과 RViz | `ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py` |
| Cartographer 지도 작성 | `ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=true` |
| 지도 저장 | `ros2 run nav2_map_server map_saver_cli -f "$HOME/waffle_map"` |
| 저장된 지도로 Nav2 시작 | `ros2 launch turtlebot3_manipulation_bringup navigation.launch.py map:="$HOME/waffle_map.yaml"` |
| NVIDIA GPU에서 컬러→흑백 변환 | `ros2 launch turtlebot3_manipulation_bringup isaac_ros.launch.py` |

텔레옵은 W/S로 전후진, A/D로 회전합니다. 스페이스로 정지합니다. 1–4로 팔 관절, 5로 그리퍼를 선택한 뒤 +/−로 움직입니다. 바퀴 명령 타임아웃은 0.5초입니다. 팔은 현재 관절 피드백을 기준으로 한 스텝씩 이동합니다. MoveIt RViz에서는 arm 또는 gripper 그룹을 선택하고 **Plan & Execute**를 누릅니다.

매핑 종료 후 Cartographer를 끄고 Nav2를 시작합니다. RViz에 `nav2_bringup/rviz/nav2_default_view.rviz`를 열고 **2D Pose Estimate**로 현재 위치를 지정한 뒤 **Nav2 Goal**을 보냅니다. Nav2 footprint는 팔을 접고 주행하는 조건입니다. 팔을 뻗은 채 이동하려면 그 자세의 점유 영역을 costmap footprint에 반영해야 합니다.

## Isaac Sim 6.1과 Isaac Lab

현재 GPU PC에서 아래 명령으로 실행합니다. Isaac Sim 6.1의 Python 프로세스가 Lyrical `rclpy`로 직접 통신합니다. 별도 배포판의 ROS 브리지를 로드할 필요가 없습니다. 다른 GPU PC에서도 Isaac Sim Python과 ROS Python 확장 모듈의 ABI가 맞아야 합니다. [Isaac Sim 6.1 ROS 환경](https://docs.isaacsim.omniverse.nvidia.com/6.1.0/installation/install_ros_other_platforms.html)

```bash
cd ~/waffle_mpx
source src/tools/lyrical_env.bash
export ROS_DOMAIN_ID=43
mkdir -p simulation
python3 src/tools/export_urdf.py simulation/waffle.urdf
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" \
  ~/isaacsim6_venv/bin/python src/sim/scene.py simulation/waffle.urdf --output simulation
```

`--headless`는 창 없이 실행합니다. `--steps 300`은 유한 프레임 점검용입니다. 출력 디렉터리의 `waffle.usda`는 Lab용 로봇, `scene.usda`는 바닥·벽·장애물과 카메라가 배치된 장면입니다. ROS 센서 발행과 명령 수신은 `scene.py` 실행 중 동작합니다. D435 모델은 이상적인 핀홀 RGB와 m 단위 32FC1 깊이를 렌더링합니다. 센서 잡음 및 실제 IR 스테레오 복원 오차는 모델링하지 않았습니다. 실물 깊이 영상의 인코딩은 장치 드라이버 설정을 따릅니다.

두 번째 터미널에서 같은 도메인을 선택하고 컨트롤러를 기동합니다.

```bash
source ~/waffle_mpx/src/tools/lyrical_env.bash
export ROS_DOMAIN_ID=43
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=isaac
```

위 기능표의 MoveIt·Cartographer·Nav2·Isaac ROS launch에 `use_sim_time:=true`를 추가합니다. 텔레옵은 `teleop --ros-args -p use_sim_time:=true`를 사용합니다. 이 장면에서 만든 예제 지도는 `~/waffle_mpx/src/maps/isaac_room.yaml`입니다.

Isaac Lab 자체 환경의 터미널에서는 다음과 같이 실행합니다. `lab_robot.py`의 `robot_config()`는 다른 Lab 환경의 scene에도 넣을 수 있습니다.

```bash
cd ~/waffle_mpx
~/IsaacLab/.venv/bin/python src/sim/lab_demo.py simulation/waffle.usda --steps 240
```

## LiDAR Auto SLAM과 실물 자율주행

LiDAR와 바퀴 odom만으로 지도를 만들고(Cartographer), Nav2로 주행하며, explore_lite로 미탐색 영역을 찾아가는 구성입니다.

`scene.py` 옵션:

| 옵션 | 내용 |
|---|---|
| (없음) | 4 × 4 m 연습용 방 |
| `--world src/sim/worlds/project3/usd/project3_layout.usda --start 0.55 0.55 0` | 프로젝트 3 공통 맵(4.4 × 6.3 m, 내부 벽 W1~W10)과 시작 구역 |
| `--obstacle bypass` / `blocking` | 공통 맵의 장애물 상자(우회 가능 / 공간 3 입구 막음) |
| `--no-cameras` | D435 렌더링을 끈다. LiDAR만 쓰는 실행에서 빠르다 |
| `--arm-pose J1 J2 J3 J4 GRIPPER` | 팔 시작 자세. 기본값은 주행 자세(0, −1.0, 0.7, 0.3 rad, 그리퍼 −0.010 m). 실물을 bringup하면 드라이버가 팔을 이 자세(`arm_ready_positions`)로 옮긴다. 접힌 휴식 자세는 `0.0353 -2.0862 1.5171 0.6865 -0.010` |

공통 맵 에셋은 `~/GIT/project3_isaac_assets /project3_isaac_assets`(2026-11-29판)에서 장면에 필요한 USD·텍스처와 README, 도면만 `sim/worlds/project3/`로 옮겼습니다. 3D 프린팅 STL, 회차 추첨, 재생성 도구는 가져오지 않았습니다. 공통 맵은 SLAM·탐색 시험용이며 미션 지도가 아닙니다.

### Isaac 공통 맵에서 Auto SLAM

위 Isaac 절처럼 `simulation/waffle.urdf`를 만든 뒤, 터미널마다 `cd ~/waffle_mpx`, `source src/tools/lyrical_env.bash`, `export ROS_DOMAIN_ID=43`을 합니다. Isaac Python 경로는 위 절과 같습니다(이 기능을 검증한 PC는 `~/pa-course/.venv-isaacsim/bin/python`).

```bash
# 터미널 1
PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" ~/isaacsim6_venv/bin/python src/sim/scene.py \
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

### 실물 로봇

```bash
# Pi: bringup (팔이 주행 자세로 움직임. 하드웨어 없이 제어 구성만 볼 때는 mode:=mock)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0          # 공식 조립 로봇 (기본 robot:=mine, 오프셋 0)
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware robot:=team \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0          # 팀원 로봇
```

다른 작업 공간을 같은 터미널에서 함께 source하지 않습니다. 같은 이름의 패키지가 겹칩니다.

## 인터페이스와 검증

| 토픽 또는 액션 | 용도 |
|---|---|
| `/cmd_vel`, `/odom` | TwistStamped 차동구동 명령과 휠 오도메트리 |
| `/joint_states` | 팔·바퀴·그리퍼의 관절 피드백 |
| `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory` | 실제 장치·mock·Isaac 공통 액션 |
| `/scan`, `/map` | base_scan 프레임의 LaserScan과 Cartographer 점유 지도 |
| `/camera/color/image_raw`, `/camera/depth/image_rect_raw` | RGB·깊이 영상, 해당 스트림의 `camera_info` |
| `/camera/color/image_mono` | Isaac ROS GPU 변환 출력 |
| `/imu` | 실물 OpenCR IMU |
| `/clock` | Isaac 시뮬레이션 시간 |

로컬 PC에서 ros2_control 4개 컨트롤러 활성화, 팔·그리퍼 액션 성공, MoveIt OMPL 계획 및 궤적 실행을 확인했습니다. RTX 5060의 Isaac Sim 6.1에서 가상 센서, 오도메트리, Cartographer 지도 저장 및 해당 지도를 사용한 Nav2 목표 도달을 확인했습니다. Isaac Lab 3.0의 Newton MJWarp에서 로봇을 로드하고 240스텝 롤아웃을 실행했습니다. Isaac ROS에서 시뮬레이터의 RGB 영상을 640×480 mono8로 변환해 수신했습니다. 실물 카메라가 BEST_EFFORT로 발행하면 isaac_ros.launch.py에 `input_qos:=SENSOR_DATA`를 지정합니다. 실물 Pi·OpenCR·LDS-03·D435 조합과 출력물의 장착 공차는 실기 검증이 남아 있습니다.

포팅 기준은 [ROBOTIS 조작 패키지 d989240](https://github.com/ROBOTIS-GIT/turtlebot3_manipulation/tree/d9892409da89a44ab1de0945a2ca3ea3fa87385f)와 [OpenMANIPULATOR-X 사양](https://docs.robotis.com/docs/systems/openmanipulator_x/overview/)입니다. 카메라 좌표는 RealSense D435 모델을 반영했습니다. 나머지 동봉 드라이버의 리비전은 [vendor 목록](vendor/revisions.repos)에 있습니다.


### Isaac 주행 구역 실험 이어서 실행

이 브랜치에는 새 로봇 URDF·메시, 주행 구역, 말차에몽·초코에몽·포켓몬 병 소품이 함께 들어 있습니다.
ROS 2 Lyrical과 Isaac Sim 6.2가 설치된 PC에서 저장소 루트 기준으로 실행합니다.

```bash
# Omniverse 이용약관에 동의한 환경에서 실행
OMNI_KIT_ACCEPT_EULA=YES tools/run_arena.sh
```

`ISAAC_SIM_PYTHON`으로 Isaac Python 경로를 지정할 수 있습니다(기본 `~/env_isaacsim62/bin/python`).
실행할 때 현재 저장소 URDF를 `simulation/arena_robot/`에 펼치고 USD로 다시 변환하므로,
이전 임시 폴더나 별도 워크스페이스의 로봇 파일이 필요하지 않습니다. 생성물은 Git에서 제외합니다.

기본 장면은 스캔 실측 기반 `arena_clean`입니다. 벽은 불투명 플라스틱으로, 물체가 약하게 반사되도록
거칠기 0.05·굴절률 1.5를 적용했습니다. 반사 확인을 위해 첫 소품은 안쪽 칸막이 바로 앞에 고정하며,
나머지 소품과 로봇은 이 자리를 피해 배치합니다(`--no-wall-prop`으로 전체 무작위 배치). F8은 충돌 형상 표시, F9는 장면 숨김, F10은 무작위 재배치입니다.

```bash
# 팀 미로와 수거함 장면으로 실행
OMNI_KIT_ACCEPT_EULA=YES tools/run_arena.sh \
  --usd sim/assets/arena_p3/arena_p3.usda --layout sim/assets/arena_p3/layout.yaml
# 창 없이 로봇·소품 로딩 확인 및 이미지 저장
OMNI_KIT_ACCEPT_EULA=YES tools/run_arena.sh --headless --steps 30 --seed 1 \
  --screenshot output/arena-preview.png
```

이 뷰어는 장면·배치 확인용입니다. ROS 미션 연동 실험은 기존 `sim/view_mission.py`와 미션 실행 절차를 사용합니다.
