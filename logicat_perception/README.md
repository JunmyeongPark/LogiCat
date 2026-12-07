# logicat_perception

PC-side `/detect` action server (`logicat_interfaces/action/Detect`). Minimal version (2026-12-07, S2).

```bash
ros2 run logicat_perception detect_server            # real robot defaults: /camera/... compressed topics
ros2 run logicat_perception detect_server --ros-args -p compressed:=false \
  -p color_topic:=/camera/color/image_raw -p depth_topic:=/camera/aligned_depth_to_color/image_raw
```

Per goal: `frames` fresh synced color + aligned-depth pairs (0 = `default_frames`, 5) → per-pixel depth median →
jaw mask (`config/wrist_jaw_mask.png`, 640x480) → floor RANSAC → cylinder/box fits (`floor.py`, `shape_fit.py`,
moved from `tools/floor_objects.py`, `tools/shape_fit.py`) → class by shape and size (`classify.py`). With
`detect_bins`, AprilTag 36h11 → `object_class "bin_tag"`, `tag_id` (`tags.py`).

| Result | Meaning |
|---|---|
| `fault H03` | fewer than `frames` pairs (or no camera_info) within `frame_timeout` |
| `fault F12`, `floor_valid false` | too few depth points, plane inliers < `min_plane_inliers`, camera < `min_camera_height` above it |
| `floor_plane` | n·p + d = 0, camera optical frame, n toward the camera (d = camera height) |
| object `yaw` | long axis on the floor, CCW from the camera forward direction, folded to (-90°, 90°]; 0 when standing |
| tag `yaw` | direction the tag faces (out of its face), CCW from forward; `position` = tag centre (depth, else PnP) |

Classes: box → `carton`; cylinder 118–145 mm → `can`; longer → `bottle`; shorter standing → `bottle` (low
confidence); shorter lying → `unknown` (partial view). No VLM yet: `classify.py` is where its probabilities go.

Parameters: `color_topic`, `depth_topic`, `info_topic`, `compressed`, `frame_id` ("" = image header), `jaw_mask`
("" = package mask, "none" = off), `default_frames`, `frame_timeout`, `sync_slop`, `min_plane_inliers`,
`min_camera_height`, `max_object_height` (0.25 m; taller clusters such as bins are not objects), `tag_size`
(**0.10 m temporary**: measure the printed tags), `tag_ids` ([30, 31, 32]; empty = any), and the fit settings of
`floor.DEFAULTS` (`min_height`, `max_range`, `ignore_bottom`, `edge_dz`, `group_m`, `min_piece`, `min_pixels`,
`min_range`, `fit`, `edge_min_pixels`, `step`).

Test: `python3 -m pytest test/test_classify.py` (rules only; no camera, no real-robot test yet).

## 실물 단독 시험 순서 (S1용, 아직 안 해 봄)

실물 bringup(카메라 켜짐)이 떠 있는 상태에서 PC 터미널 하나로 한다. 매개변수는 노드 시작 때만 읽으므로 값을
바꾸려면 서버를 끄고 `-p 이름:=값`으로 다시 띄운다. 각 단계에서 이상하면 다음 단계로 가지 말고 그 자리에서 고친다.

### 0. 먼저 정할 값

| 값 | 확인 방법 | 바꾸는 곳 |
|---|---|---|
| 태그 실제 크기 `tag_size` | 인쇄한 태그의 검은 정사각형 바깥 한 변을 자로 잰다 (흰 여백 빼고) | `-p tag_size:=0.0xx` |
| jaw 마스크 해상도 | 1단계의 camera_info `width`·`height`가 **640 x 480**이어야 마스크가 쓰인다 (다르면 말없이 건너뜀) | 해상도를 맞추거나 `tools/make_jaw_mask.py`로 다시 만들고 `-p jaw_mask:=경로` |
| 함 몸통이 물체로 잡히는지 | 5단계에서 함 쪽에 `unknown`·`carton` 등이 나오는지 본다. 함 높이가 0.25 m보다 낮으면 잡힌다 | 함 높이 > 0.18 m면 `-p max_object_height:=0.20`. 더 낮으면 S2에 알림 |

### 1. 토픽 확인 (도메인 31)

```bash
export ROS_DOMAIN_ID=31
ros2 topic list | grep -E '^/camera/'
ros2 topic hz /camera/color/image_raw/compressed                      # 30 Hz 근처
ros2 topic hz /camera/aligned_depth_to_color/image_raw/compressedDepth # 30 Hz 근처
ros2 topic echo --once /camera/color/camera_info --field header.frame_id
ros2 topic echo --once /camera/color/camera_info --field width         # 640
ros2 topic echo --once /camera/color/camera_info --field height        # 480
```

- 이름이 다르면(예: `/camera/camera/...`, `/camera/wrist_d435/...`) 2단계에서 `color_topic`·`depth_topic`·`info_topic`을 그 이름으로 준다.
- compressed 토픽이 없고 raw만 있으면 `-p compressed:=false`와 raw 토픽 이름(`/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`)을 준다.
- `frame_id`가 TF에 있는지: `ros2 run tf2_ros tf2_echo map <frame_id>` (mission이 이 frame으로 map 변환을 찾는다).

### 2. 서버 띄우기

```bash
export ROS_DOMAIN_ID=31
ros2 run logicat_perception detect_server --ros-args -p tag_size:=0.0xx   # 0단계에서 잰 값
```

시작 로그 `/detect ready: color ..., depth ..., info ..., compressed ..., jaw mask on, tag size ...`에서 토픽과
`jaw mask on`을 본다.

### 3. 바닥만 (관측 자세, 시야에 물체 없음)

팔을 관측 자세로 두고(S1 방식대로), 카메라 시야에 바닥만 보이게 한다.

```bash
ros2 action send_goal --feedback /detect logicat_interfaces/action/Detect "{detect_bins: false, frames: 5}"
```

| 볼 것 | 정상 |
|---|---|
| `fault.code` | `''` (H03이면 토픽·compressed 문제, F12면 바닥 평면 실패) |
| `floor_valid` | `true` |
| `floor_plane` | 4번째 값 d = 카메라 렌즈에서 바닥까지 높이 [m]. 줄자로 잰 값과 ±2 cm 안 |
| `detections` | 비어 있음. 무언가 나오면 위치(`position`, 카메라 광학 좌표: x 오른쪽, y 아래, z 앞)로 무엇인지 찾는다 (집게·로봇 몸통이면 jaw 마스크 확인, 화면 아래쪽이면 `-p ignore_bottom:=0.15`) |

서버 로그의 `inliers`가 50 % 아래면 바닥이 화면을 조금만 차지한 것: 자세를 더 아래로.

### 4. 물체 1개 → 3종

먼저 선 캔 1개를 카메라 앞 0.4–0.6 m 바닥에 둔다 (0.35 m보다 가까우면 집게 잡음으로 보고 버림).

```bash
ros2 action send_goal /detect logicat_interfaces/action/Detect "{detect_bins: false, frames: 5}"
```

| 볼 것 | 선 캔에서 정상 |
|---|---|
| `object_class` / `posture` | `can` / `1`(standing). 눕히면 `2`(lying)이고 `yaw`가 캔 방향 (앞 기준 반시계 +) |
| `position.z` | 카메라에서 캔 중심까지 앞 거리, 잰 값과 ±3 cm |
| `height` | 0.13 근처 |
| `partial` | `false` (화면 가장자리·집게에 닿으면 `true`) |
| `confidence` | 0.8 근처 (모양이 잘 안 맞으면 낮아짐) |

다음으로 캔·병·종이팩을 서로 5 cm 이상 떨어뜨려 한 화면에 두고 같은 명령 1회. 기대: `can`, `bottle`, `carton`
각 1개. 틀리면 서버 로그의 모양 문자열(직경·길이 mm)을 기록해 S2에 준다 (분류는 크기 규칙: 원통 118–145 mm = can,
더 길면 bottle, 상자 = carton, 짧게 누운 원통 = unknown).

### 5. 함 태그 1회

함 하나를 태그가 보이게 1 m 안에 두고:

```bash
ros2 action send_goal /detect logicat_interfaces/action/Detect "{detect_bins: true, frames: 5}"
```

| 볼 것 | 정상 |
|---|---|
| `object_class` / `tag_id` | `bin_tag` / 그 함의 번호 (30·31·32) |
| `position.z` | 태그 중심까지 앞 거리, 잰 값과 ±3 cm. 태그 중심에 뎁스가 없으면 `tag_size`로 계산하므로 크기가 틀리면 거리도 비례해서 틀림 |
| `yaw` | 태그가 카메라를 정면으로 보면 ±π 근처 (태그 면이 보는 방향, 앞 기준 반시계) |
| 그 밖의 detections | 함 몸통이 `unknown` 등으로 함께 나오면 0단계 `max_object_height` 조정 |

태그가 안 나오면: 거리를 줄이거나 태그를 화면 가운데로. 다른 id가 나오면 `-p "tag_ids:=[30, 31, 32]"`가 맞는지 본다.
