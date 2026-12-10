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
| `fault H03` | fewer than `frames` pairs (or no camera_info) within `frame_timeout` (default 0 = wait until they come; then H03 only when the goal is canceled) |
| `fault F12`, `floor_valid false` | too few depth points, plane inliers < `min_plane_inliers`, camera < `min_camera_height` above it |
| `floor_plane` | n·p + d = 0, camera optical frame, n toward the camera (d = camera height) |
| object `yaw` | long axis on the floor, CCW from the camera forward direction, folded to (-90°, 90°]; 0 when standing |
| tag `yaw` | direction the tag faces (out of its face), CCW from forward; `position` = tag centre (depth, else PnP) |

Classes: box → `carton`; cylinder 118–145 mm → `can`; longer → `bottle`; shorter standing → `bottle` (low
confidence); shorter lying → `unknown` (partial view). No VLM yet: `classify.py` is where its probabilities go.

Parameters: `color_topic`, `depth_topic`, `info_topic`, `compressed`, `frame_id` ("" = image header), `jaw_mask`
("" = package mask, "none" = off), `default_frames`, `frame_timeout`, `sync_slop`, `image_reliability` (colour/depth subscription: `best_effort`
default, `reliable` for the real robot over Wi-Fi, where best-effort compressedDepth messages are lost whole),
`image_subscription` (`always` default; `on_demand` subscribes colour/depth only while goals run and drops them
`image_linger` s (5.0) after the last goal, so the camera sends nothing over Wi-Fi while the robot drives; the first
goal after a drop waits for the new subscription, ~0.5-1.5 s more),
`min_plane_inliers`,
`min_camera_height`, `max_object_height` (0.25 m; taller clusters such as bins are not objects), `tag_size`
(**0.10 m temporary**: measure the printed tags), `tag_ids` ([30, 31, 32]; empty = any), `save_dir` ("" = off; else
each goal writes `color.jpg`, median `depth.png` (mm) and `K.txt` to `save_dir/<stamp>/` for offline regression), and
the fit settings of `floor.DEFAULTS` (`min_height`, `max_range`, `ignore_bottom`, `edge_dz`, `group_m`, `min_piece`,
`min_pixels`, `min_range`, `fit`, `edge_min_pixels`, `step`).

The server log has one line per fitted cluster (shape string such as `cylinder standing d52 L131 mm fit 0.95`, xyz,
height, pixels, edge; clusters taller than `max_object_height` are marked dropped) and one summary line per goal.

`ros2 run logicat_perception detect_check [--bins]` sends one goal and prints the result in tape-measure terms: camera
height above the floor, optical-axis tilt, and per detection forward / left [cm] from the floor point under the lens.

Test: `python3 -m pytest test/test_classify.py` (rules only; no camera, no real-robot test yet).

## 실물 단독 시험 순서 (아직 실물에서 해 보지 않음)

실물 bringup(카메라 켜짐)이 떠 있는 상태에서 PC 터미널 하나로 한다. 매개변수는 노드 시작 때만 읽으므로 값을
바꾸려면 서버를 끄고 `-p 이름:=값`으로 다시 띄운다. 각 단계에서 이상하면 다음 단계로 가지 말고 그 자리에서 고친다.
로봇은 움직이지 않는다. 물체와 함은 사람이 옮긴다.

**그리퍼를 닫아 둔다.** jaw 마스크(`config/wrist_jaw_mask.png`)는 그리퍼가 닫힌 상태에서 만든 것이다. 열려 있으면
jaw가 화면 가운데를 가리고 마스크도 맞지 않는다. bringup은 그리퍼를 켜질 때 위치 그대로 잡으므로 `/joint_states`의
`gripper_left_joint`가 닫힘(−0.003 근처)인지 먼저 본다.

**마스크는 2026-12-02 한 로봇(robot:=mine)의 손목 D435로 만든 것이다.** 다른 로봇은 브래킷 조립이 조금만 달라도 jaw가
다른 화소에 보인다. 2단계에서 `-p save_dir:=<폴더>`를 주고 3단계를 1회 한 뒤, 저장된 `color.jpg`의 회색 영역이 jaw와
차체를 덮는지 눈으로 본다. 어긋나면 `tools/make_jaw_mask.py`(그리퍼 닫힘, 관측 자세)로 그 로봇의 마스크를 만들고
`-p jaw_mask:=<경로>`로 준다.

### 0. 먼저 정할 값

| 값 | 확인 방법 | 바꾸는 곳 |
|---|---|---|
| 태그 실제 크기 `tag_size` | 인쇄한 태그의 검은 정사각형 바깥 한 변을 자로 잰다 (흰 여백 빼고) | `-p tag_size:=0.0xx` |
| jaw 마스크 해상도 | 1단계의 camera_info `width`·`height`가 **640 x 480**이어야 마스크가 쓰인다 (다르면 말없이 건너뜀) | 해상도를 맞추거나 `tools/make_jaw_mask.py`로 다시 만들고 `-p jaw_mask:=경로` |
| 함 몸통이 물체로 잡히는지 | 5단계에서 함 쪽에 `unknown`·`carton` 등이 나오는지 본다. 함 높이가 0.25 m보다 낮으면 잡힌다 | 함 높이 > 0.18 m면 `-p max_object_height:=0.20`. 더 낮으면 선 병(0.2 m 안팎)과 높이로 구별할 수 없으니 이슈로 남긴다 |

### 1. 토픽 확인 (로봇과 같은 도메인)

```bash
export ROS_DOMAIN_ID=<로봇 도메인>     # Pi bringup과 같은 번호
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
export ROS_DOMAIN_ID=<로봇 도메인>     # Pi bringup과 같은 번호
ros2 run logicat_perception detect_server --ros-args -p tag_size:=0.0xx -p save_dir:=$HOME/detect_capture   # 잰 값, 장면 저장
```

시작 로그 `/detect ready: color ..., depth ..., info ..., compressed ..., jaw mask on, tag size ...`에서 토픽과
`jaw mask on`을 본다.

### 3. 바닥만 (관측 자세, 시야에 물체 없음)

팔은 bringup 직후 자세(= 관측 자세 [0, −0.446, −1.072, 1.985])로 두고 그리퍼는 닫는다. 카메라 시야에 바닥만 보이게 한다.

```bash
ros2 action send_goal --feedback /detect logicat_interfaces/action/Detect "{detect_bins: false, frames: 5}"
ros2 run logicat_perception detect_check          # 같은 요청, 결과를 cm로: 카메라 높이, 광축 각도, 물체 앞·왼쪽
```

`detect_check`의 앞·왼쪽 거리는 렌즈 바로 아래 바닥 점에서 잰다. 줄자로 재기 쉬운 값이다(`position.z`는 광축 방향이라
재기 어렵다). 4·5단계에서도 같은 명령을 쓰고, 태그는 `--bins`를 붙인다.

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
각 1개. 틀리면 서버 로그의 `obj` 줄(모양 문자열: 직경·길이 mm)을 기록해 이슈에 붙인다 (분류는 크기 규칙: 원통 118–145 mm = can,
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
