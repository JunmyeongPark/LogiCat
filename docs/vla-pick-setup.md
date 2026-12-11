# VLA 집기 구성 지시서 (가중치 위치, 카메라·팔 설정)

작성 2026-12-11. 2026-12-10~11 pa01(robot `mine`)에서 VLM 검출 + VLA 집기를 개별 실험하고 미션 스택으로 옮겼습니다. 이 문서는 그때 쓴 구성을 다른 PC·로봇에서 **똑같이** 만들기 위한 것입니다. 숫자는 모두 코드에 들어 있는 값이고, 출처 파일을 같이 적었습니다.

- 개별 실험: `learning/smolvla/integ.sh` → `learning/smolvla/robot_run.py --detect`. 팔을 OpenCR에 직접 붙여서 돌립니다(usb_to_dxl 펌웨어).
- 미션 스택: `ros2 launch logicat_mission real.launch.py vla:=true`. 실행 노드는 model_server, detect_server(`classifier:=vlm`), pick_server(`/execute_pick`)이고, ros2_control 위에서 돕니다(manipulation 펌웨어). 순서와 설정은 개별 실험과 같습니다(`learning/smolvla/pick_detect.py`, `pick_server.py`).

## 1. 가중치

### 1.1 필요한 파일

| 폴더 | 크기 | 들어갈 위치 (PC) | 쓰는 곳 |
|---|---|---|---|
| `center_v1_015000/pretrained_model` | 1.2 GB | `~/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model` | `real.launch.py` `vla_model` 기본값, `integ.sh` `MODEL` 기본값 |
| `smolvlm2_500m_video_instruct` | 1.9 GB | `~/.cache/logicat/ckpt/smolvlm2_500m_video_instruct` | `learning/smolvla/vla_policy.py` `SMOLVLM2_DIR` (토크나이저·설정) |

- 학습한 정책(SmolVLA center_v1, 15000 스텝)의 가중치는 `pretrained_model/model.safetensors` **하나에 다 들어 있습니다.** VLM 분류도 같은 가중치를 공유합니다.
- `smolvlm2_500m_video_instruct`에서 실제로 읽는 것은 토크나이저와 설정 파일(약 5 MB)뿐입니다. `vla_policy.py`가 `load_vlm_weights = False`로 불러서, 안의 `model.safetensors`(2.0 GB)는 읽지 않습니다. 다만 폴더 구성을 원본과 같게 두려고 USB에는 통째로 넣었습니다.
- 그래서 USB에 넣은 총량은 3.1 GB이고, 꼭 필요한 양은 약 1.2 GB입니다.

### 1.2 USB에서 옮기기

USB(라벨 `writable`, ext4 파티션)의 `logicat_weights/` 폴더 구성:

```
logicat_weights/
├── SHA256SUMS
├── center_v1_015000/pretrained_model/      # 정책
└── smolvlm2_500m_video_instruct/           # 토크나이저·설정 (+ 쓰지 않는 VLM 가중치)
```

USB를 꽂고, 마운트 위치(`/media/<사용자>/writable` 등)에서 실행합니다.

```bash
cd /media/$USER/writable*/logicat_weights && sha256sum -c SHA256SUMS
```

```bash
mkdir -p ~/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000 ~/.cache/logicat/ckpt
```

```bash
cp -r /media/$USER/writable*/logicat_weights/center_v1_015000/pretrained_model ~/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/
```

```bash
cp -r /media/$USER/writable*/logicat_weights/smolvlm2_500m_video_instruct ~/.cache/logicat/ckpt/
```

다른 위치에 두려면 `real.launch.py vla_model:=<pretrained_model 경로>`(미션) 또는 `MODEL=name=<경로> learning/smolvla/integ.sh`(개별 실험)로 넘깁니다. `smolvlm2_500m_video_instruct` 위치는 코드에 고정되어 있습니다.

### 1.3 파이썬 환경 (PC)

`learning/smolvla/README.md`와 같습니다. 인터넷 없이 돌리려면 `HF_HUB_OFFLINE=1`을 둡니다.

```bash
uv venv -p 3.12 ~/.venvs/smolvla && VIRTUAL_ENV=~/.venvs/smolvla uv pip install "lerobot[smolvla] @ git+https://github.com/huggingface/lerobot@aa2cdaeffedf0919f8a9e3ca26fa21d5fdbb3cea" pytest
```

- GPU 메모리는 모델 하나에 약 2 GB입니다. 다른 GPU 프로그램(게임 등)이 같이 돌면 추론이 150 ms에서 400 ms로 느려집니다(2026-12-11 측정).

## 2. 네트워크 (실험 때 구성)

| 항목 | 값 |
|---|---|
| 망 | 휴대폰 핫스팟. Pi `172.20.10.2`, 노트북 `172.20.10.3` |
| ROS | `ROS_DOMAIN_ID=42`, Fast DDS discovery server를 노트북에서 띄움 (`fastdds discovery -i 0 -p 11811`) |
| 양쪽 환경변수 | `ROS_DISCOVERY_SERVER=<노트북 IP>:11811` |
| CLI로 토픽 보기 | `ROS_SUPER_CLIENT=TRUE` (**대문자**), `ros2 topic list`는 daemon 경유(`--no-daemon`이면 안 보임) |
| 주의 | 노트북에 USB 테더링 등 두 번째 IP가 생기면 DDS가 끊깁니다. 충전 케이블로 생긴 USB 네트워크는 끊고 씁니다. 2.4 GHz 핫스팟은 영상 대역폭이 모자랍니다 |

## 3. 카메라 (손목 RealSense D435)

### 3.1 개별 실험 (`tools/pa01_vla.sh train`)

| 항목 | 값 | 출처 |
|---|---|---|
| 컬러 | 640×480, **30 fps, 자동 노출** (데이터셋을 녹화한 설정) | `tools/pa01_vla.sh` train |
| 깊이 | 640×480, 15 fps, 컬러에 정렬(`align_depth.enable:=true`) | 같음 |
| VLA 입력 | Pi의 `tools/wrist_cam_mjpeg.py --no-crosshair --quality 90` → `http://<Pi>:8080/stream` (MJPEG **q90, 매 프레임**) | 같음 |
| 검출 입력 | `tools/wrist_cam_throttle.py --hz 10`으로 10 Hz만 Wi-Fi로 보냄 (`/camera/wrist_d435_lo`) | 같음 |
| 네임스페이스 | `camera_namespace:=camera camera_name:=wrist_d435` | 같음 |

### 3.2 미션 스택 (같은 영상이 되게 맞춘 값)

| 항목 | 값 |
|---|---|
| bringup | `robot.launch.py mode:=hardware camera:=true camera_fps:=30 robot:=mine` (컬러·깊이 640×480 30 fps, 자동 노출) |
| VLA 입력 | Pi에서 `python3 tools/wrist_cam_mjpeg.py --no-crosshair --quality 90 --topic /camera/color/image_raw`를 따로 띄우고, PC에서 `vla_image_url:=http://<Pi>:8080/stream` |
| 검출 입력 | `/camera/color/image_raw/compressed` + `/camera/aligned_depth_to_color/image_raw/compressedDepth`, Wi-Fi에서는 detect_server `image_reliability:=reliable` |

- 검출 때 그리퍼는 **닫아 둡니다**(−0.010 m). 검출 마스크 `logicat_perception/config/wrist_jaw_mask.png`가 닫힌 턱 모양이기 때문입니다. 학습 데이터는 연 상태로 녹화했으므로, VLA로 넘어갈 때 joint1 회전과 같이 엽니다.
- 손목 카메라 아래쪽 절반은 턱이나 그 스테레오 그림자라서 깊이가 없습니다. 그래서 0.27 m보다 가까운 것은 검출하지 않습니다(`floor.py` `min_range`).

## 4. 팔 (OpenMANIPULATOR-X, robot `mine`)

### 4.1 OpenCR 펌웨어와 드라이버

| | 개별 실험 | 미션 스택 |
|---|---|---|
| 펌웨어 | usb_to_dxl (패스스루). Pi `tools/ser_bridge.py /dev/ttyACM0 1000000 5555`로 TCP 중계 | turtlebot3_manipulation (V230127R1, ID 200) |
| 제어 | PC `robot_run.py`가 모터에 직접 목표 tick 전송 | ros2_control (`turtlebot3_manipulation_hardware`) |

- 둘을 오가려면 OpenCR을 다시 구워야 합니다. Pi(aarch64)에서는 ROBOTIS 굽기 도구(32비트)가 돌지 않아서, PC에 OpenCR을 꽂고 `opencr_ld_shell_x86`으로 구웠습니다.
- manipulation 펌웨어는 한 번 대답하는 데 약 35 ms가 걸립니다. 그래서 ros2_control 주기는 약 12 Hz입니다(`/joint_states`).
- 드라이버는 PR #37에서 이 지연을 견디게 고쳤습니다.
  - 포트를 비우고, 응답을 100 ms까지 기다리고, 3회 재시도합니다.
  - IMU 재보정 명령은 응답이 없는 게 정상이라 1회만 보냅니다.

### 4.2 자세·속도·그리퍼

| 항목 | 값 | 출처 |
|---|---|---|
| 관측(시작) 자세 | joint1~4 = `0.0, -0.446, -1.072, 1.985` rad (검출은 joint1 0) | `integ.sh --start-pose`, `pick_server.py start_pose` |
| 이동 프로파일 | 가속 10, 속도 40 (DYNAMIXEL 단위) | `leader_follower.GOTO_ACC/GOTO_VEL`, `pick_server goto_profile` |
| VLA 중 프로파일 | 가속 20, 속도 150 | `robot_run --acc/--vel`, `pick_server vla_profile` |
| 도착 판정 | 모든 관절이 목표에서 40 tick 안 | `robot_run.wait_ticks`, `pick_server.wait_arrived` |
| 그리퍼 열기 | 0.0215 m | `GRIP_OPEN` |
| 그리퍼 닫기 | **−0.010 m** (URDF 하한, `mission.yaml grip.closed`) | `--grip-closed`, `--detect-grip` |
| 빈손 판정 | 닫힘 + 0.002 m 이하 = 빈손 | `mission.yaml grip.empty_margin` |
| 쥐는 전류 | can 90, bottle 90, carton 60 (raw) | `GRIP_CURRENT` |

### 4.3 VLA 실행 설정

| 항목 | 값 |
|---|---|
| 모델 | center_v1 15k (1.1절) |
| 지시문 | `pick up the <standing/lying> <can/bottle/carton>` |
| 주기 | 10 Hz (데이터셋 10 fps) |
| 목표 보간 | 한 스텝을 5조각, 20 ms 간격으로 전송 (`--interp 5`) |
| 청크 | 10스텝마다 새로 예측, 앙상블 가중치 exp(−0.1 × 경과 스텝) |
| 한 스텝 최대 변화 | 0.12 rad |
| 시간 제한 | 150스텝 (15 s) |
| joint1 | 물체 쪽으로 돌린 값에 고정하고, 정책에는 0으로 줌(상대값). 데이터셋의 joint1이 ±0.17 rad 안이기 때문 |
| 멈춤 | 관절이 안정됨(`approach_stop.py`), 또는 TCP가 0.8 s 동안 1 cm 안에 머물고 물체까지 3 cm 이내 |
| 밀어 넣기 | 물체 거리보다 1.5 cm 넘게 짧으면 TCP를 높이·각도 그대로 앞으로, 2 cm씩 최대 8 cm |
| 끝 | 클래스별 전류로 닫고, 쥔 채 시작 자세(joint1은 물체 쪽)로 복귀 |

## 5. 검출 규칙 (오검출이 미검출보다 나쁨)

`learning/smolvla/robot_run.py`와 같은 값을 `learning/smolvla/pick_detect.py`에서 씁니다.

| 항목 | 값 |
|---|---|
| 분류 | VLM 확률 × 모양 우도(`floor_classify.py` / `vlm_classify.py`). 크롭에서 다른 물체는 회색으로 가림 |
| 통과 확률 | 전체가 보이는 물체 0.6 이상 |
| 일부만 보인 물체(partial) | 0.9 이상이고 자세(서 있음/누움)를 알 때만 목표. 아니면 다시 봄 |
| 클래스 크기 [mm] (긴 변 최소~최대, 짧은 변 최대, 가운데 변 최대) | can 95~150, 70, 75 / bottle 120~260, 68, 68 / carton 70~160, 65, 80 |
| 로봇 몸체 | base_link x 0.07 m 미만, \|y\| 0.18 m 미만은 버림 |
| 벽 박스 | 물체 위치에 LiDAR 점 묶음이 12 cm보다 길면 벽 박스로 버림 |
| 다시 보기 (아래 잘림) | joint2~4 = `-0.42, -0.80, 2.02` (카메라 74° 내려다봄) |
| 다시 보기 (위 잘림) | 관측 자세에서 joint4 −0.25 |
| 다시 보기 (옆 잘림) | joint1을 물체 쪽으로. 다시 봐도 안 보이면 물체 오른쪽으로 0.25 rad 더 돌려 턱 왼쪽에 보이게 |
| 아무것도 없을 때 | joint1 −0.30(관측 자세), 그다음 같은 joint1에서 아래로 보기 |
| 다시 보기 범위 | joint1 축에서 0.42 m 안의 물체만, 최대 2번 |
| 목표 | 미션은 planning_master가 고른 클래스, 지정이 없으면 가장 가까운 물체 |

## 6. 실행 순서

### 6.1 개별 실험 그대로 (usb_to_dxl 펌웨어)

```bash
fastdds discovery -i 0 -p 11811
```

```bash
tools/pa01_vla.sh train
```

```bash
learning/smolvla/integ.sh
```

### 6.2 미션 스택 (manipulation 펌웨어)

Pi:

```bash
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware camera:=true camera_fps:=30 robot:=mine opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```

```bash
python3 tools/wrist_cam_mjpeg.py --no-crosshair --quality 90 --topic /camera/color/image_raw
```

PC, 집기 하나만 시험할 때 (planning_master 없이, 2026-12-11에 쓴 방법). 세 서버를 각각 띄웁니다.

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/model_server.py --ros-args -p model:=$HOME/vla_dataset/runs/center_v1_1209_1642/checkpoints/015000/pretrained_model
```

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/pick_server.py --ros-args -p image_url:=http://172.20.10.2:8080/stream
```

```bash
ros2 run logicat_perception detect_server --ros-args -p classifier:=vlm -p image_reliability:=reliable
```

```bash
python3 tools/pick_once.py
```

- `tools/pick_once.py`는 `/execute_pick`만 부릅니다. 검출부터 복귀까지 실험 순서 그대로 한 번 돕니다. `--class can`처럼 클래스를 정할 수 있습니다.

PC, 미션 전체:

```bash
ros2 launch logicat_mission real.launch.py vla:=true vla_image_url:=http://172.20.10.2:8080/stream
```

- `vla:=true`면 model_server와 pick_server를 같이 띄우고, detect_server는 `classifier:=vlm`, control은 `arm.pick_method:=vla`가 됩니다.
- Wi-Fi에서는 detect_server에 `image_reliability: reliable`을 `detect_params` 파일로 넘깁니다.
- 미션 전체는 아직 실물에서 돌려 보지 않았습니다.
- 2026-12-11 결과: 서 있는 카톤, 누운 카톤 모두 성공. 10.1 Hz, 추론 157 ms.
