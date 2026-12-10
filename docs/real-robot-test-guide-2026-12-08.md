# 실물 시험 가이드 — 2026-12-08

> **우리 로봇(`robot:=mine`, 도메인 31) 기준 날짜판이다. 팀원은 [real-robot-test-guide.md](real-robot-test-guide.md)를 본다. 팀원 로봇은 bringup 명령에서 `robot:=mine`을 뺀다(기본 team).** 12-08에는 계획이 바뀌어 이 순서대로 실물 시험을 하지 않았다.
>
> **2026-12-10부터 위치 추정은 Pi의 AMCL([yawcomp_localization_kit](../yawcomp_localization_kit/README.md))로 하고, 주행 중에는 Cartographer와 Nav2를 띄우지 않는다. 아래 B(Cartographer)·C(Nav2) 단계는 옛 순서다. 지금 순서는 [real-robot-bringup.md](real-robot-bringup.md)와 [real-robot-test-guide.md](real-robot-test-guide.md)를 본다.**

작성 2026-12-07 밤(마스터 세션). 기준은 `planning/bin-first-mission` **473cce0**이고, 이 문서를 넣은 커밋도 같은 브랜치에 있다.

내일 로봇 앞에서 순서대로 따라 하는 체크리스트다. 명령의 자세한 설명은 다음 문서에 있다.
- [real-robot-bringup.md](real-robot-bringup.md): 띄우는 순서, 터미널 설정, 끄기
- `logicat_perception/README.md`: `/detect` 단독 시험
- `logicat_executor/README.md`: 집기·놓기 단독 시험

**아직 실물에서 이 순서대로 돌려 본 적이 없다.** 한 단계가 이상하면 다음 단계로 가지 말고 그 자리에서 기록한다.

## 0. 한눈에

| 단계 | 하는 일 | 로봇이 움직이나 | 승인 |
|---|---|---|---|
| 준비 | 로봇을 미로 시작 자리에 놓기, 체크리스트 | 아니오 | – |
| A | ① Pi bringup (`robot:=mine`) | **팔이 주행 자세로 감** | 필요 |
| B | ② PC Cartographer | 아니오 | – |
| C | ③ Pi Nav2 | 아니오(띄우기만) | – |
| D | ④ H1–H7 하드웨어 감시 | 아니오 | – |
| E | `/detect` 단독 시험 | 아니오 | – |
| F | 실행기 단독 시험(그리퍼 → 접근 자세 → 집기 → 놓기) | **팔·그리퍼** | 단계마다 |
| G | 미로 지도 만들고 `maze.yaml` 채우기 | 바퀴(지도 만들 때) | 필요 |
| H | ⑤ 미션 1회 | **바퀴·팔 전부** | 필요 |

A–D는 미션을 띄우기 위한 기본이다. E–F는 미션 없이 부품을 하나씩 확인한다. G–H가 실제 미션이다. 시간이 모자라면 A–F까지만 해도 내일 성과로 충분하다.

## 1. 12-07 밤 기준 상태

| 항목 | 상태 |
|---|---|
| PC 코드 | `planning/bin-first-mission` 473cce0. 공유 install은 logicat_mission 81044e7, logicat_executor 473cce0, logicat_perception 20:06 빌드 |
| Pi 코드 | 07e77e4 판의 bringup·description·hardware·tools를 rsync했고 빌드도 끝났다(rc 0). Pi에서 쓰지 않는 logicat_mission·interfaces는 12-03 옛 판 그대로다 |
| Pi 백업 | `~/LogiCat_src_backup_20261207_2058.tar.gz` (덮기 전 src, 10.6 MB) |
| Pi nav2 footprint | PC 값 `[[-0.210,-0.158],[0.100,-0.158],[0.100,0.158],[-0.210,0.158]]`으로 맞춤 |
| 로봇 종류 | **`robot:=mine`** (관절 영점 보정 0, joint3 하한 −1.08). 빼면 기본값 `team`이 들어가 팔이 90° 틀어진다 |
| 실행기 관절 한계 | team과 mine이 겹치는 구간(473cce0, joint4 상한 2.042) |
| 그리퍼 값 | 열기 명령 0.0215, 닫기 −0.003, 미션 `open_threshold` 0.020, `empty_margin` 0.002 |
| 상태기계 결정 | F30 = (b) 한 번 더 보고, 그래도 안 되면 멈춤. D16 = footprint 그대로 |
| 시험 | 단위 시험 전부 통과. 가짜 세계 14/14 통과(81044e7). 새 경로 S17·L10·L11·곧게 접근·목표 이동은 단위 시험만 거쳤다 |
| 비어 있는 값 | `maze.yaml`의 `viewpoints`·`bin_poses`, `tag_size`(0.10 임시), `bin_release_z`(0.25 미확인), 물체 3종을 쥔 그리퍼 값 |

## 2. 시작 전 체크리스트

- [ ] **로봇을 미로 시작 자리에 놓는다.** Cartographer를 켜는 순간의 로봇 자세가 지도 원점이 되고, `maze.yaml` 좌표도 그 원점을 기준으로 한다. 놓은 자리와 방향을 바닥에 테이프로 표시해 둔다(다시 켤 때 같은 자리에 놓아야 한다).
- [ ] 배터리를 확인하고, 팔 앞 0.4 m 안을 비운다. 팔 옆에서 한 사람이 대기한다.
- [ ] PC 저장소가 최신인지 확인한다: `git -C ~/GIT/LogiCat/src pull --ff-only`. 새 커밋이 있으면 바뀐 패키지만 빌드한다.
- [ ] PC에서 도메인 31을 쓰는 프로세스가 없는지 본다: `grep -l "ROS_DOMAIN_ID=31" /proc/[0-9]*/environ 2>/dev/null`.
- [ ] 시계: Pi `chronyc tracking | grep "System time"`. PC와 차이가 0.1 s 안이어야 한다(12-07에는 47 ms).
- [ ] Pi 터미널은 `.bashrc`가 옛 `~/waffle_mpx`를 먼저 불러온다. LogiCat은 새 tmux 세션에서 `bash -c`로 직접 불러온다.

## 3. 단계별 순서

PC 터미널 설정은 [real-robot-bringup.md 1절](real-robot-bringup.md#1-터미널-설정)을 그대로 쓴다. 모든 PC 터미널에서 먼저 한다.

### A. ① Pi bringup — 팔이 움직임, 승인 필요

```bash
tmux new-session -d -s bringup bash -c "source /opt/ros/lyrical/setup.bash && source ~/LogiCat/install/setup.bash && \
  export ROS_DOMAIN_ID=31 ROS_STATIC_PEERS=<PC 주소> && \
  ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware robot:=mine camera:=true \
  opencr_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0 2>&1 | tee -ia ~/bringup_\$(date +%Y%m%d).log; exec bash"
```

| 볼 것 | 정상 |
|---|---|
| `ros2 control list_controllers` | 6개 active |
| 팔 | 접힌 자세에서 주행 자세(= 관측 자세)로 간다. `/joint_states`가 `[0, −0.446, −1.072, 1.985]` 근처 |
| PC에서 토픽 | `/scan`, `/odom`, `/joint_states`, `/camera/color/image_raw/compressed`가 보인다 |

- **팔이 옆으로 크게 돌기 시작하면** `robot:=mine`이 빠진 것이다. 팔을 손으로 받친 채 `tmux attach -t bringup` → Ctrl+C.
- 끌 때는 반드시 tmux 안에서 Ctrl+C로 끈다. kill·SIGTERM으로 끄면 팔 토크가 남는다.

### B. ② PC Cartographer — 움직임 없음

```bash
ros2 launch turtlebot3_manipulation_cartographer cartographer.launch.py start_rviz:=false
```

- 이때 지도 원점이 정해진다. **시험이 끝날 때까지 다시 켜지 않는다.** 다시 켜야 하면 로봇을 테이프 자리로 되돌린 뒤 켠다.
- RViz로 보려면 따로 띄운다. 지도가 라이다 모양대로 그려지는지 본다.

### C. ③ Pi Nav2 — 띄우기만

Pi에서 새 tmux 창을 하나 더 쓴다(같은 환경 설정):
```bash
ros2 launch turtlebot3_manipulation_bringup auto_slam.launch.py \
  start_cartographer:=false start_nav2:=true start_explore:=false \
  max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false
```
- "Managed nodes are active"가 20–45 s 안에 나오면 정상이다.
- 미확인: `backup:=false`가 행동 트리의 BackUp 복구만 빼는지 모른다. 미션은 `/backup` 액션을 직접 부른다. H단계에서 후진(RETREAT)이 거절되면 이 값부터 의심한다.

### D. ④ H1–H7 하드웨어 감시 — 움직임 없음

```bash
ros2 launch logicat_mission real.launch.py hardware_only:=true
ros2 topic echo /hw/state        # 다른 터미널
```
- 감시 항목(H01–H06)이 모두 정상이어야 한다: 모터 응답, 과부하·과열, 카메라 프레임, 배터리, `/scan`·`/odom`·`/joint_states`·컨트롤러, `map → odom`, 시각 차.
- 비정상이 나오면 그 이유를 적고, 원인을 고친 뒤 다시 본다.
- 확인이 끝나면 **Ctrl+C로 끈다.** H단계에서 미션을 따로 띄우기 때문이다.

### E. `/detect` 단독 시험 — 움직임 없음

`logicat_perception/README.md` "실물 단독 시험 순서" 0–5단계를 따른다. 요약하면 이렇다.

1. 토픽 이름과 해상도를 확인한다(640 × 480이어야 jaw 마스크가 쓰인다).
2. **태그 크기를 잰다.** 검은 정사각형 바깥 한 변이다. 서버는 `ros2 run logicat_perception detect_server --ros-args -p tag_size:=<잰 값>`으로 띄운다.
3. 바닥만 보이게 해서 `floor_valid` true를 확인한다. 바닥까지 높이는 줄자로 잰 값과 ±2 cm 안이어야 한다.
4. 선 캔 1개로 `can` / standing을 확인한다. 다음으로 캔·병·팩 3종을 한 화면에 두고 확인한다.
5. 함 태그 1개(30·31·32)를 읽는다. 거리는 ±3 cm 안이어야 한다.

### F. 실행기 단독 시험 — 팔·그리퍼, 단계마다 승인

`logicat_executor/README.md` "실물 단독 시험 순서" 0–5단계를 따른다. 실행기는 느린 설정으로 띄운다.
```bash
ros2 run logicat_executor ik_executor --ros-args \
  -p grip_open:=0.0215 -p move_time:=4.0 -p segment_time:=3.0 -p gripper_time:=1.5
```
1. 그리퍼만 열고 닫는다. 빈손으로 닫으면 −0.001 이하, 열면 0.020보다 커야 한다. 캔·병·팩을 손으로 넣고 닫아 각 값을 적는다.
2. 접근 자세까지만 보낸다(내려가지 않음). 예상 집게 끝 위치는 x 0.12 m, 높이 0.139 m다. 2 cm 넘게 다르면 멈추고 기록한다.
3. 바닥 캔 1개를 집는다(x 0.19, y 0).
4. 함 높이에서 놓는다. 먼저 함 입구 높이를 재서 `bin_release_z`를 정한다.
5. 바닥에 내려놓는다(x 0.16).

- 멈출 때는 `send_goal` 터미널에서 Ctrl+C를 누른다. 목표가 취소되고 팔이 그 자리에 선다. 실행기 노드를 끄면 이미 보낸 한 구간은 끝까지 움직이니 주의한다.

### G. 미로 지도와 `maze.yaml` — 바퀴 움직임, 승인 필요

1. 지도를 만든다. 둘 중 하나로 한다.
   - 로봇을 천천히 몰아서 미로 전체를 라이다로 훑는다. 주행 명령 `/cmd_vel`은 TwistStamped다.
   - 또는 H단계를 `maze:=` 없이 돌린다. 그러면 frontier 탐색만으로 지도를 만든다.
2. 지도가 나오면 RViz에서 좌표를 읽어 `logicat_mission/config/maze.example.yaml`의 복사본을 채운다.
   - `viewpoints`: 함까지 가는 길의 스캔 지점 `[x, y, yaw_deg, …]`. 마지막은 함이 보이는 자리다.
   - `bin_poses`: 함 3개의 대략 중심과 놓을 때 바라볼 방향 `[x, y, yaw_deg] × 3`.
   - `home_pose`(선택): 없으면 미션 시작 자세를 쓴다.
   - 값이 없는 키는 주석으로 둔다. 빈 목록 `[]`을 쓰면 노드가 시작하지 않는다.
3. 파일은 저장소 밖(예: `~/GIT/LogiCat/maze_2026-12-08.yaml`)에 두고, 시험이 끝나면 저장소에 넣을지 정한다.

### H. ⑤ 미션 1회 — 바퀴·팔 전부, 승인 필요

```bash
ros2 launch logicat_mission real.launch.py maze:=<maze.yaml> \
  detect_params:=<tag_size 등 넣은 yaml, 선택> executor_params:=<bin_release_z 등, 선택>
ros2 service call /hw/start std_srvs/srv/Trigger          # 감시 항목이 모두 정상일 때만 RUN
ros2 topic echo /mission/state --field state_line          # 상태 보기
```
- `/detect`·`/execute_pick`·`/execute_place` 서버가 같이 뜬다. E·F에서 잰 값(`tag_size`, `bin_release_z`)은 매개변수 파일로 넣는다.
- 처음에는 물체 1개, 함 1개로 시작한다. 잘 되면 3개로 늘린다.
- 멈추기
  - 미션: `ros2 service call /hw/stop std_srvs/srv/Trigger`
  - 바퀴: Pi에서 `bash ~/LogiCat/src/tools/dev/real_estop.sh`(Nav2 목표 취소, 바퀴 정지)
  - 리셋: `ros2 service call /mission/reset std_srvs/srv/Trigger`, 고장 상태면 `/hw/reset`

## 4. 비상시

1. 미션: `/hw/stop`, 바퀴: `real_estop.sh`.
2. 팔: `send_goal` 터미널에서 Ctrl+C.
3. 그래도 안 되면 팔을 손으로 받친 채 Pi bringup tmux에서 Ctrl+C를 누른다. 토크가 꺼져 팔이 떨어지니 먼저 받친다. 그래도 안 되면 전원 스위치를 끈다.

## 5. 재서 적을 값

| 값 | 어디서 재나 | 넣을 곳 |
|---|---|---|
| 태그 한 변 `tag_size` | E-2, 자 | `/detect` 매개변수 |
| 바닥까지 카메라 높이 | E-3, 줄자 | 확인용(±2 cm) |
| 빈손 닫힘·열림 위치 | F-1, `/joint_states` | mission `grip.*`, 실행기 `grip_*` 확인 |
| 캔·병·팩 쥔 위치 | F-1·F-3 | mission `grip.open_threshold`(지금 0.020) |
| 접근 자세 집게 끝 위치 | F-2, 자 | IK 팔 길이·영점(sim 값) 확인 |
| 함 입구 높이 → `bin_release_z` | F-4, 자 | 실행기 매개변수(x 0.25에서 0.27 이하) |
| 운반 자세에서 쥔 물체 앞 끝 | H, 자 | D16: footprint 앞 0.100을 넘으면 운반 자세를 당기거나 footprint를 늘린다 |
| `viewpoints`·`bin_poses` | G, RViz | `maze.yaml` |

## 6. 알고 들어갈 위험

- IK 팔 길이·영점(TOOL 0.112)과 `PICK_VIEW_POSE`는 sim 값이다. 그래서 F-2가 중요하다.
- 물체가 함에 들어갔는지(F31)는 실행기가 보지 않는다. 눈으로 본다. 그리퍼 쥐는 힘(`gripper_goal_current`)도 아직 넣지 않았다.
- 새 상태기계 경로는 가짜 세계에서 한 번도 지나가지 않았다: 함 태그 다시 보기 S17, 재질 다시 읽기 L10, 놓기 실패 뒤 다른 방향 L11, 벽 앞 곧게 이동, 도착 뒤 회전용 목표 이동. 실물에서 처음 나올 수 있다.
- Isaac `sim/scene.py`·`sim/can_teacher_ik.py`는 아직 옛 그리퍼 값(−0.010 / 0.019)이다. 화면 보기용이고 실물에는 영향이 없다.
- Pi의 logicat_mission은 12-03 옛 판이다. 미션은 PC에서 돌리니 Pi에서 미션을 띄우지 않는다.

## 7. 끝낼 때

1. PC 미션 → Pi Nav2 → Pi bringup(tmux 안에서 Ctrl+C, 팔이 접히는지 본다) → PC Cartographer 순서로 끈다.
2. Pi OS 종료는 sudo 암호가 필요하므로 사람이 직접 한다.
3. 결과와 잰 값을 `docs/WORKING-STATUS.local.md`에 적고, 바꾼 값은 커밋한다(`planning/bin-first-mission`, main·fair-eval 금지).
