# 텔레오퍼레이션 데이터 수집 도구

이 폴더에는 OpenCR 설정, ROS 2 관절 상태·목표 전달, 시연 녹화와 에피소드 추출 도구가 있습니다. SmolVLA 모델이나 체크포인트, 학습 환경 없이 실행할 수 있습니다. 현재 하드웨어 연결 코드는 OpenCR과 팔 4축 및 그리퍼가 달린 OpenMANIPULATOR-X를 지원합니다.

| 스크립트 | 역할 |
|---|---|
| `configure_opencr_teleop.py` | JSON의 실측 교정값과 제어 한계를 비활성 상태의 OpenCR에 전달합니다. |
| `opencr_joint_states.py` | OpenCR 상태를 읽어 리더 또는 팔로워 관절 상태를 발행합니다. 선택적으로 USB 목표 수신을 확인할 수 있습니다. |
| `teleop_relay.py` | 리더의 관절과 그리퍼 값을 보정해 팔로워 목표를 발행합니다. |
| `record_teleop.py` | ROS 2 토픽을 MCAP에 녹화하고 에피소드의 과제 문장, 물체 종류, 성공 여부를 기록합니다. 물체 이름은 프로젝트에 맞게 지정할 수 있습니다. |
| `bag_to_episode.py` | 녹화한 관절 상태, 목표, 손목 RGB를 같은 시간 간격으로 맞춰 에피소드 파일을 생성합니다. |
| `teleop_schema.py` | 관절 순서, 메시지 변환, 기본 토픽 이름을 정의합니다. |

[구현 TODO와 완료 기준](TODO.md)

## 두 로봇 설치와 실행 순서

| 장비 | 설치 및 역할 |
|---|---|
| 리더 OpenCR | `firmware/opencr_teleop` 스케치. USB로 리더 Pi에 연결합니다. |
| 팔로워 OpenCR | 같은 스케치. USB로 팔로워 Pi에 연결합니다. |
| 각 로봇의 Pi | 아래의 경량 배포 파일과 Pi용 런타임 패키지. 각 팔의 실측값으로 만든 역할별 JSON과 USB 장치 경로가 필요합니다. 팔로워 쪽에서 손목 카메라 RGB를 발행합니다. |
| 수집 PC | ROS 2 Lyrical, 이 도구 폴더와 녹화·변환 의존 패키지. 외부 카메라 RGB가 PC에서 구독 가능해야 합니다. 최종 변환에는 기존 SmolVLA의 LeRobot 환경을 사용합니다. |

### 1. Pi로 필요한 파일만 복사하기

Pi에 전체 LogiCat 저장소를 복사하거나 `colcon build`를 실행할 필요가 없습니다. PC의 LogiCat 저장소에서 아래 명령으로 **6개 파일**만 묶습니다. Python 3개는 USB 설정·상태 브리지·공통 모듈이고 나머지 3개는 OpenCR 빌드용입니다. 녹화, 에피소드 변환, LeRobot 변환은 수집 PC에 둡니다.

```bash
cd /home/pa28/workspaces/LogiCat
tar -czf /tmp/logicat-teleop-pi.tar.gz \
  tools/teleop_dataset/configure_opencr_teleop.py \
  tools/teleop_dataset/opencr_joint_states.py \
  tools/teleop_dataset/teleop_schema.py \
  firmware/opencr_teleop/opencr_teleop.ino \
  firmware/teleop_control/library.properties \
  firmware/teleop_control/src/LogiCatTeleopControl.h
ls -lh /tmp/logicat-teleop-pi.tar.gz
scp /tmp/logicat-teleop-pi.tar.gz pi:
```

`pi`는 현재 팔로워 Pi의 SSH 별칭입니다. 리더 Pi가 준비되면 마지막 줄의 `pi:`만 리더 Pi의 SSH 주소로 바꿔 같은 압축 파일을 보냅니다. 각 Pi에서 다음을 실행합니다.

```bash
mkdir -p "$HOME/logicat-teleop"
tar -xzf "$HOME/logicat-teleop-pi.tar.gz" -C "$HOME/logicat-teleop"
export LOGICAT="$HOME/logicat-teleop"
```

각 로봇에 맞는 교정 JSON은 해당 Pi에 별도로 복사합니다. 기존 명령 단절 시험 스크립트가 필요한 경우에만 `tools/teleop_dataset/follower_hold_test.py`를 같은 도구 폴더에 추가합니다.

### 2. 두 Pi에 런타임 설치하기

먼저 장비의 ROS Lyrical APT 저장소를 설정합니다. 기존 LogiCat의 Ubuntu 24.04 수집 PC는 NVIDIA Isaac ROS 저장소를 사용합니다. 장비의 Ubuntu 버전에 맞는 저장소 설정은 [LogiCat 설치 가이드](../../docs/install.md)를 따릅니다. `sudo apt update` 뒤 `apt-cache policy ros-lyrical-ros-base`에서 `Candidate: (none)`이 나오면 저장소부터 설정합니다.


두 Pi에서 각각 실행합니다. 이미지에 이미 설치된 패키지는 다시 빌드할 필요가 없습니다. 아래는 USB·ROS 상태 브리지에 필요한 런타임 패키지입니다. 손목 카메라 드라이버는 팔로워 Pi에서 기존 카메라 구성을 사용합니다.

```bash
sudo apt update
apt-cache policy ros-lyrical-ros-base
sudo apt install --no-install-recommends ros-lyrical-rclpy ros-lyrical-sensor-msgs \
  ros-lyrical-rmw-cyclonedds-cpp python3-serial python3-numpy

source /opt/ros/lyrical/setup.bash
python3 -c 'import numpy, rclpy, serial; from sensor_msgs.msg import JointState; print("ROS 및 USB 준비 완료")'
```

압축을 푼 Pi에서 두 Python 도구를 확인합니다.

```bash
python3 "$HOME/logicat-teleop/tools/teleop_dataset/opencr_joint_states.py" --help
python3 "$HOME/logicat-teleop/tools/teleop_dataset/configure_opencr_teleop.py" --help
```

### 3. 필요한 경우 OpenCR 펌웨어 빌드·업로드하기

Pi의 Python 도구는 압축을 푼 뒤 런타임 패키지를 설치하면 실행할 수 있습니다. ROS 워크스페이스 빌드는 필요 없습니다. OpenCR에 사용할 텔레옵 펌웨어가 이미 올라가 있으면 이 단계 전체를 건너뜁니다. 펌웨어를 처음 올리거나 업데이트할 때만 아래에서 OpenCR 스케치를 빌드하고 업로드합니다.

두 OpenCR에는 같은 펌웨어를 올립니다. 빌드 환경에는 Arduino CLI, OpenCR Core, 해당 Core에서 실행 가능한 ARM 컴파일러, Dynamixel2Arduino가 필요합니다. LogiCat의 제어 라이브러리는 `--library`로 함께 지정합니다. 아래 명령은 각 Pi에서 이미 설치된 Arduino CLI와 설정 파일을 사용한 예입니다. 포트 이름은 해당 보드의 연결 경로로 지정합니다.

```bash
export LOGICAT="$HOME/logicat-teleop"
export OPENCR_PORT=/dev/ttyACM0

"$HOME/opencr-build/bin/arduino-cli" compile \
  --config-file "$HOME/opencr-build/arduino-cli.yaml" \
  --fqbn OpenCR:OpenCR:OpenCR --library "$LOGICAT/firmware/teleop_control" \
  --output-dir "$HOME/opencr-build/teleop-out" "$LOGICAT/firmware/opencr_teleop"

"$HOME/opencr-build/bin/arduino-cli" upload \
  --config-file "$HOME/opencr-build/arduino-cli.yaml" \
  --fqbn OpenCR:OpenCR:OpenCR -p "$OPENCR_PORT" \
  --input-dir "$HOME/opencr-build/teleop-out" "$LOGICAT/firmware/opencr_teleop"
```

### 4. 로봇별 교정 적용과 ROS 설정

Pi 두 대와 수집 PC에서 같은 ROS 도메인을 사용합니다. 기존 LogiCat은 도메인 28과 Cyclone DDS를 사용합니다. 유니캐스트 피어 설정을 쓰는 경우 두 번째 Pi도 각 장비의 피어 설정에 반영합니다.

```bash
source /opt/ros/lyrical/setup.bash
export ROS_DOMAIN_ID=28
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

업로드 뒤 각 Pi에서 자신의 교정 JSON을 보드에 전달합니다. `ARM_CONFIG`에는 리더 또는 팔로워의 실제 JSON 경로를 지정합니다. 두 JSON에 각 팔의 제로·방향·관절 한계·제어 설정을 기록하고, 팔로워 JSON에는 그리퍼 위치와 전류 상한을 포함합니다. 예전 팔로워 시험 수치를 두 로봇의 공통 교정값으로 사용하지 않습니다.

```bash
export LOGICAT="$HOME/logicat-teleop"
export OPENCR_PORT=/dev/ttyACM0
python3 "$LOGICAT/tools/teleop_dataset/configure_opencr_teleop.py" \
  --port "$OPENCR_PORT" --config "$ARM_CONFIG"
```

**현재 실행 범위.** `opencr_joint_states.py`의 `--role leader`와 `--role follower`는 각 Pi에서 USB 상태를 ROS로 내보냅니다. 각각 모터 다섯 개의 `--zeros`, `--signs`가 필요하고, 팔로워에는 `--gripper-ticks OPEN CLOSED`도 필요합니다. `teleop_relay.py`는 팔로워 URDF 및 두 팔 사이 교정값을 받아 `/leader/joint_states`에서 `/follower/goal`을 만듭니다. 현재 USB 브리지의 `--probe-goals`는 수신 확인용입니다. 두 팔을 활성화하고 팔로워 구동·종료까지 담당하는 실물 운용 진입점과 사용자 로봇별 설정은 아직 준비되지 않았습니다. 위 설치·설정 절차만으로 팔로워가 리더를 따라 움직이지 않습니다.

### 5. 수집 PC에 런타임 설치하기

```bash
sudo apt update
apt-cache policy ros-lyrical-ros-base
sudo apt install ros-lyrical-ros-base ros-lyrical-rclpy ros-lyrical-sensor-msgs \
  ros-lyrical-rosbag2 ros-lyrical-rosbag2-py ros-lyrical-rosbag2-storage-mcap \
  ros-lyrical-rmw-cyclonedds-cpp python3-numpy python3-opencv

source /opt/ros/lyrical/setup.bash
python3 -c 'import cv2, numpy, rclpy, rosbag2_py; from sensor_msgs.msg import JointState; print("Python 준비 완료")'
ros2 pkg prefix rosbag2_storage_mcap
```

### 6. 수집 PC에서 녹화하고 변환하기

리더·팔로워와 두 카메라의 ROS 토픽을 실행한 뒤, 수집 PC에서 세션을 열어 같은 과제의 시연을 반복할 수 있습니다. `EXTERNAL_RGB_TOPIC`에는 실제 외부 카메라 토픽을 넣습니다.

```bash
python3 tools/teleop_dataset/record_teleop.py runs/can-pick --session \
  --external-topic "$EXTERNAL_RGB_TOPIC" \
  --task "캔을 집어 지정된 곳에 내려놓기" --object can
```

Enter로 시작하고 시연이 끝나면 다시 Enter를 누릅니다. 성공은 `s`, 실패는 `f`로 표시합니다. 각 시연의 원본 MCAP은 `bags/ep_NNNN`, 10 fps 에피소드는 `episodes/ep_NNNN`에 저장됩니다. 다음 녹화를 시작하기 전 `q`를 누르면 끝납니다. 같은 폴더로 다시 실행하면 저장된 번호 다음부터 이어집니다. 과제나 물체가 바뀌면 새 세션을 엽니다.

녹화 또는 변환이 실패하면 세션을 종료하고 오류를 표시합니다. 이미 저장된 원본이 있으면 그대로 남습니다. 최종 LeRobot 변환은 LogiCat의 `learning/smolvla/to_lerobot.py`에서 실행합니다.

**수집과 저장.** 운용 경로가 준비되면 수집 PC에서 `/follower/joint_states`, `/follower/goal`, 손목 RGB와 외부 RGB를 구독할 수 있는 상태에서 위 `--session` 명령을 실행합니다. 예시 경로 `runs/can-pick`은 수집 PC에서 명령을 실행한 폴더를 기준으로 해석됩니다. 지정한 세션 폴더 안에 다음이 쌓입니다.

| 위치 | 내용 |
|---|---|
| `bags/ep_0001/` | 원본 MCAP과 메타데이터. 손목·외부 영상, 팔로워 실측 관절 상태·전류, 팔로워 목표와 시연 결과 |
| `episodes/ep_0001/` | 10 fps 손목 영상, 5차원 실측 상태·목표, 에피소드 메타데이터 |
| 별도 `--root` 경로 | 기존 SmolVLA가 읽는 최종 LeRobot 데이터셋 |

```bash
python3 /home/pa28/workspaces/LogiCat/learning/smolvla/to_lerobot.py runs/can-pick \
  --root datasets/can-pick --repo-id logicat/can-pick
```

기본 LeRobot 변환은 성공 에피소드를 사용합니다. 실패 에피소드는 세션에 남으며 최종 데이터셋에 포함하려면 `--keep-failed`를 지정합니다.

## 출력 형식

- `episodes/ep_NNNN/data.npz`에 5차원 `state`와 `action`을 저장합니다.
- `rgb/`에 손목 영상의 JPEG 프레임을 저장합니다. 기본 출력은 10 fps이며 현재 손목 영상 규격은 640 × 480입니다.
- `meta.json`에 과제 문장, 물체 종류, 성공 여부, 프레임률을 저장합니다.
- 원본 MCAP에 외부 RGB와 모터 전류를 보존합니다. 녹화할 때 프로젝트에서 사용할 토픽 이름을 지정합니다.

LogiCat에서는 `learning/smolvla/to_lerobot.py`로 추출한 에피소드를 LeRobot 데이터셋으로 변환합니다. 다른 프로젝트에서는 원본 MCAP이나 추출한 에피소드를 해당 프로젝트의 형식으로 변환해 사용할 수 있습니다.
