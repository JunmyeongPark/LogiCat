# LogiCat 텔레옵 시연 수집

> **2026-12-07: 더 키우지 않는다.** 시연 수집은 팀원 경로 `learning/teleop/leader_follower.py`로 한다([통합 보고서](../../docs/vla-control/2026-12-07-teleop-merge/report.md)). 이 폴더는 기록으로 둔다.

**현재 상태** · 팔로워 위치 제어 릴레이와 반복 녹화 도구가 있습니다. 팔로워 Pi 설치와 단독 bringup부터 진행할 수 있습니다. 리더 상태 발행 명령도 제공하며, 두 번째 팔에서의 연결 검증, `observe` 자동 진입과 실물 추종 검증이 남아 있습니다. [구현 TODO](TODO.md)

- **팔로워 Pi**에서 Waffle ROS bringup, 기존 팔·그리퍼 위치 컨트롤러, 손목 카메라를 실행합니다.
- **리더 Pi**에서 리더 관절 상태를 발행합니다.
- **수집 PC**에서 릴레이, 외부 카메라, 녹화와 변환을 실행합니다.

## 1. 수집 PC에서 팔로워 Pi로 파일 복사

지금 Pi에 압축을 푼 `logicat-teleop-pi.tar.gz`는 이전 USB 시험용 도구 묶음입니다. 아래 Waffle용 묶음을 별도로 복사합니다. 필요한 ROS 패키지 소스 4개와 bringup이 설치할 스크립트 3개만 포함합니다.

**수집 PC의 로컬 터미널**

```bash
cd /home/pa28/workspaces/LogiCat
tar -czf /tmp/logicat-waffle-follower.tar.gz \
  turtlebot3_manipulation_bringup \
  turtlebot3_manipulation_description \
  turtlebot3_manipulation_hardware \
  vendor/coin_d4_driver \
  tools/teleop tools/gpu_inputs tools/gpu_h264
scp /tmp/logicat-waffle-follower.tar.gz pi:
```

`pi`는 현재 팔로워 Pi의 SSH 별칭입니다. 전체 LogiCat, Cartographer, 학습 패키지는 Pi에 복사하지 않습니다.

## 2. 팔로워 Pi에서 압축 해제, 설치 및 빌드

**팔로워 Pi의 SSH 터미널**

```bash
mkdir -p "$HOME/logicat-waffle/src"
tar -xzf "$HOME/logicat-waffle-follower.tar.gz" -C "$HOME/logicat-waffle/src"

sudo apt update
sudo apt install --no-install-recommends \
  build-essential cmake python3-colcon-common-extensions ros-lyrical-ament-cmake \
  ros-lyrical-robot-state-publisher ros-lyrical-xacro ros-lyrical-realsense2-camera \
  ros-lyrical-controller-manager ros-lyrical-ros2controlcli \
  ros-lyrical-joint-trajectory-controller \
  ros-lyrical-joint-state-broadcaster ros-lyrical-diff-drive-controller \
  ros-lyrical-imu-sensor-broadcaster ros-lyrical-dynamixel-sdk

source /opt/ros/lyrical/setup.bash
cd "$HOME/logicat-waffle"
colcon build --merge-install --executor sequential \
  --packages-select coin_d4_driver turtlebot3_manipulation_description \
    turtlebot3_manipulation_hardware turtlebot3_manipulation_bringup \
  --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg prefix turtlebot3_manipulation_bringup
```

마지막 명령이 `$HOME/logicat-waffle/install` 경로를 출력하면 빌드한 패키지를 찾은 것입니다. 이 명령은 Cartographer를 빌드하지 않습니다. Ubuntu 버전에 맞는 ROS APT 저장소가 필요한 경우 [LogiCat 설치 가이드](../../docs/install.md)의 저장소 설정을 먼저 적용합니다.

## 3. 팔로워 Pi에서 펌웨어 확인 후 bringup 실행

팔로워 위치 제어는 **Waffle 호환 3 Mbps 펌웨어**를 사용합니다. 이미 올라가 있다면 업로드를 건너뜁니다. USB 시험용 `opencr_teleop.ino`를 사용 중이라면 Waffle용 이미지로 교체해야 합니다. 기존 팔로워 Pi에 있는 검증 이미지와 업로더 경로를 사용합니다.

**팔로워 Pi에서, 펌웨어 교체가 필요한 경우에만**

```bash
firmware=/tmp/logicat-waffle3-flash.ZX6n8I/logicat_waffle3.opencr
test -r "$firmware" && (
  cd "$HOME/opencr_firmwares/opencr_update" &&
  bash update.sh /dev/ttyACM0 "$firmware"
)
```

이 이미지의 이전 업로드 로그는 CRC `DA062E`를 기록했습니다. 임시 폴더에 이미지가 없으면 Waffle 3 Mbps 이미지를 다시 준비해야 합니다. 원본 제조사 이미지와 파일을 혼용하면 기존 3 Mbps 모터 설정과 맞지 않을 수 있습니다.

**팔로워 Pi에서 bringup 시작** · 이 명령은 팔을 초기 자세로 움직입니다. 현장에서 이동 공간을 확보한 뒤 실행합니다.

```bash
source /opt/ros/lyrical/setup.bash
source "$HOME/logicat-waffle/install/setup.bash"
export ROS_DOMAIN_ID=28
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/cyclonedds_logicat.xml"
unset ROS_STATIC_PEERS

ros2 launch turtlebot3_manipulation_bringup robot.launch.py \
  mode:=hardware opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```

bringup 터미널을 열어 둡니다. 같은 ROS 환경을 설정한 새 Pi 터미널에서 다음을 확인합니다.

```bash
ros2 control list_controllers
ros2 topic echo /joint_states --once
```

팔·그리퍼 컨트롤러가 `active`이고 `joint1`~`joint4`, `gripper_left_joint`의 상태가 보이면 다음 단계로 넘어갑니다. 이 하드웨어 구성의 해당 5축 `JointState.effort` 값은 전류[A]입니다.

## 4. 리더 Pi로 복사하고 관절 상태 발행

리더는 USB로 연결한 OpenCR에서 관절값을 읽어 `/leader/joint_states`에 발행합니다. 이 단계에서 리더를 움직이는 명령은 보내지 않습니다. 팔 관절은 rad, 그리퍼는 m입니다. 팔의 초기값은 릴레이가 자동으로 읽고, 그리퍼를 m로 바꾸는 데 필요한 열림·닫힘 tick만 처음 한 번 읽습니다.

**수집 PC에서** 다음 파일만 묶어 리더 Pi로 보냅니다. `leader-pi`는 리더 Pi의 실제 SSH 별칭 또는 `사용자@주소`로 바꿉니다.

```bash
cd /home/pa28/workspaces/LogiCat
tar -czf /tmp/logicat-leader.tar.gz \
  tools/teleop_dataset/opencr_joint_states.py tools/teleop_dataset/teleop_schema.py \
  firmware/opencr_teleop/opencr_teleop.ino firmware/teleop_control/library.properties \
  firmware/teleop_control/src/LogiCatTeleopControl.h
scp /tmp/logicat-leader.tar.gz leader-pi:
```

**리더 Pi에서** 압축을 풀고 런타임을 설치합니다. 기존 ROS Lyrical APT 저장소를 사용합니다.

```bash
mkdir -p "$HOME/logicat-leader"
tar -xzf "$HOME/logicat-leader.tar.gz" -C "$HOME/logicat-leader"
sudo apt update
sudo apt install --no-install-recommends ros-lyrical-ros-base ros-lyrical-rclpy \
  ros-lyrical-sensor-msgs ros-lyrical-rmw-cyclonedds-cpp python3-serial python3-numpy

source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=28
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export LEADER_BRIDGE="$HOME/logicat-leader/tools/teleop_dataset/opencr_joint_states.py"
export OPENCR_PORT=/dev/ttyACM0
python3 "$LEADER_BRIDGE" --help
```

리더 OpenCR에는 `opencr_teleop` 스케치를 사용합니다. 이미 해당 펌웨어가 올라가 있으면 건너뜁니다. 아래 명령은 기존 LogiCat과 같은 Arduino CLI/OpenCR 빌드 환경이 있는 리더 Pi용입니다. 새 Pi에 그 환경이 없으면 먼저 해당 도구를 구성하거나 다른 빌드 장비에서 이미지를 만들어야 합니다. 스케치는 모터 ID 11–15와 3 Mbps 버스를 사용합니다.

```bash
leader_root="$HOME/logicat-leader"
arduino="$HOME/opencr-build/bin/arduino-cli"
arduino_config="$HOME/opencr-build/arduino-cli.yaml"

"$arduino" compile --config-file "$arduino_config" --fqbn OpenCR:OpenCR:OpenCR \
  --library "$leader_root/firmware/teleop_control" \
  --output-dir "$HOME/opencr-build/leader-out" "$leader_root/firmware/opencr_teleop" &&
"$arduino" upload --config-file "$arduino_config" --fqbn OpenCR:OpenCR:OpenCR \
  -p "$OPENCR_PORT" --input-dir "$HOME/opencr-build/leader-out" \
  "$leader_root/firmware/opencr_teleop"
```

### 최초 1회 · 리더 그리퍼의 열린 위치와 닫힌 위치 저장

리더 Pi의 같은 터미널에서 실행합니다. 리더의 토크가 꺼져 있고 그리퍼를 손으로 움직일 수 있어야 합니다. 이 작업은 그리퍼 모터가 보고하는 **엔코더 tick을 그리퍼 위치(m)로 변환**하기 위한 두 기준점을 저장합니다. 팔 4축의 시작 자세는 릴레이가 시연 시작 시 자동으로 읽습니다.

```bash
read -r -p "리더 그리퍼를 열고 Enter: " &&
open_tick=$(python3 "$LEADER_BRIDGE" --role leader --port "$OPENCR_PORT" --read-gripper-tick) &&
read -r -p "리더 그리퍼를 닫고 Enter: " &&
closed_tick=$(python3 "$LEADER_BRIDGE" --role leader --port "$OPENCR_PORT" --read-gripper-tick) &&
printf '%s %s\n' "$open_tick" "$closed_tick" > "$HOME/logicat-leader/gripper-ticks.txt"
```

1. 첫 `read`는 열린 위치를 손으로 잡고 Enter를 누를 때까지 기다립니다. Enter를 누르면 Python이 USB로 OpenCR에 상태를 한 번 요청하고, 그리퍼 모터(ID 15)의 현재 tick만 출력합니다. 셸의 `$(...)`가 이 값을 `open_tick`에 넣습니다.
2. 두 번째 `read`는 닫힌 위치에서 Enter를 기다립니다. 같은 방식으로 두 번째 읽기 값을 `closed_tick`에 넣습니다. 두 번 모두 현재 상태를 읽는 명령입니다. 스크립트에서 그리퍼 위치나 토크를 제어하지 않습니다.
3. `printf`는 두 값을 **열림 tick, 닫힘 tick 순서**로 한 줄에 저장합니다. 다음 시연에서도 같은 파일을 읽습니다. `&&`로 이어져 있어 중간 명령이 실패하면 그 뒤 명령과 파일 저장을 실행하지 않습니다. 두 끝점은 서로 달라야 하며 엔코더의 짧은 방향 기준으로 반 바퀴 미만이어야 합니다. 이 조건은 아래 브리지 시작 시 검사합니다.

### 매 세션 · 리더 관절 상태 발행

```bash
read -r open_tick closed_tick < "$HOME/logicat-leader/gripper-ticks.txt" &&
python3 "$LEADER_BRIDGE" --role leader --port "$OPENCR_PORT" \
  --gripper-ticks "$open_tick" "$closed_tick"
```

1. `read`는 저장해 둔 한 줄을 읽어 첫 숫자를 `open_tick`, 둘째를 `closed_tick`에 넣습니다. 새로 손으로 끝점을 잡는 과정은 없습니다.
2. Python 브리지는 `$OPENCR_PORT`에서 리더의 5축 상태를 기본 **30 Hz**로 읽습니다. 팔 관절 위치는 rad로 변환합니다. 그리퍼는 현재 tick이 두 끝점 사이에서 차지하는 비율을 계산해, 열린 끝점에는 `+0.019 m`, 닫힌 끝점에는 `−0.010 m`를 대응시킵니다. 숫자의 부호는 Waffle 그리퍼 관절 좌표의 규약입니다. 두 끝점 밖의 값은 해당 끝점으로 제한합니다.
3. 변환된 상태는 ROS 2의 `/leader/joint_states`에 계속 발행됩니다. 수집 PC 릴레이가 이 토픽을 읽어 팔로워 위치 목표를 계산하므로, 시연 중에는 실행한 터미널을 열어 둡니다.

리더 브리지를 실행해 둔 뒤 수집 PC에서 `ros2 topic echo /leader/joint_states --once`로 확인합니다. 팔로워와 PC가 유니캐스트 Cyclone DDS 설정을 쓰는 경우 리더의 피어 주소도 반영합니다. 위치 제어 운용용 교정 JSON은 필요 없습니다.

## 5. 수집 PC 환경과 릴레이

**수집 PC의 로컬 터미널**

```bash
sudo apt update
sudo apt install ros-lyrical-ros-base ros-lyrical-rmw-cyclonedds-cpp \
  ros-lyrical-rclpy ros-lyrical-sensor-msgs ros-lyrical-trajectory-msgs \
  ros-lyrical-rosbag2 ros-lyrical-rosbag2-py ros-lyrical-rosbag2-storage-mcap \
  python3-numpy python3-opencv

source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=28
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$HOME/cyclonedds_logicat.xml"
unset ROS_STATIC_PEERS

cd /home/pa28/workspaces/LogiCat
python3 tools/teleop_dataset/teleop_relay.py --help
ros2 topic list
```

기존 유니캐스트 DDS 구성이 있다면 두 Pi와 PC가 서로 발견하도록 피어 주소를 맞춥니다. 수집 PC의 DDS 파일 위치가 다르면 `CYCLONEDDS_URI`를 실제 경로로 바꿉니다.

**리더 상태가 준비되고 팔로워가 `observe`에 정착한 뒤** 같은 PC 터미널에서 실행합니다. 릴레이는 두 팔의 초기 관절값을 읽고, 팔로워 초기값에 리더 변화량을 더해 위치 명령을 보냅니다.

```bash
export FOLLOWER_URDF="$HOME/logicat-follower.urdf"
ros2 param get /robot_state_publisher robot_description --hide-type --timeout 5 > "$FOLLOWER_URDF" &&
python3 -c 'import sys, xml.etree.ElementTree as ET; assert ET.parse(sys.argv[1]).getroot().tag == "robot"' "$FOLLOWER_URDF" &&
python3 tools/teleop_dataset/teleop_relay.py --waffle --urdf "$FOLLOWER_URDF"
```

## 6. 수집 PC에서 반복 녹화 및 변환

팔로워 상태, 릴레이 목표, 손목 RGB와 외부 RGB가 PC에서 수신되는 상태에서 실행합니다. `--external-topic`은 `ros2 topic list`에서 확인한 실제 외부 RGB 토픽으로 바꿉니다. 수집 PC의 새 터미널에는 5단계와 같은 ROS 환경을 설정합니다.

```bash
cd /home/pa28/workspaces/LogiCat
python3 tools/teleop_dataset/record_teleop.py runs/can-pick --session \
  --state-topic /joint_states --external-topic /external/image_raw/compressed \
  --task "캔을 집어 지정된 곳에 내려놓기" --object can
```

시작과 종료에 Enter를 누릅니다. 성공은 `s`, 실패는 `f`로 기록합니다. 다음 녹화 시작 전 `q`로 세션을 종료합니다. 같은 폴더로 다시 실행하면 다음 번호부터 이어집니다.

| 수집 PC 경로 | 내용 |
|---|---|
| `runs/can-pick/bags/ep_0001/` | 손목·외부 RGB, 위치·전류, 팔로워 목표, 시연 메타데이터가 포함된 원본 MCAP |
| `runs/can-pick/episodes/ep_0001/` | 10 fps 손목 영상, 5차원 실측 상태와 목표, 과제·물체·성공 여부 |
| `datasets/can-pick/` | 아래 변환 명령의 최종 LeRobot 데이터셋 |

**수집 PC의 기존 SmolVLA/LeRobot 환경에서**

```bash
cd /home/pa28/workspaces/LogiCat
python3 learning/smolvla/to_lerobot.py runs/can-pick \
  --root datasets/can-pick --repo-id logicat/can-pick
```

변환은 기본적으로 성공 에피소드를 사용합니다. 실패도 포함하려면 `--keep-failed`를 추가합니다.

## 이전 USB 시험 자료

기존 전류 제어 시험은 [OpenCR 스케치](../../firmware/opencr_teleop/opencr_teleop.ino), [설정 스크립트](configure_opencr_teleop.py), [시험 설정과 기록](../../docs/vla-control/2026-12-04-teleop/report.md)에 남아 있습니다.
