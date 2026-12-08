# PR: planning/bin-first-mission → main (2026-12-08 판)

[12-04 판](PR_planning-bin-first-mission_2026-12-04.md)은 병합되지 않았다. 이 판은 그 내용에 12-07·12-08 커밋을 더한 것이다. 이 PR 하나로 브랜치 전체가 들어간다.

## 요약

- 미션 상태 기계(`logicat_mission`)를 실물에서 돌릴 수 있게 PC 쪽 서버 두 개를 새로 넣었다.
  - `logicat_perception`: `/detect`. 손목 D435로 바닥 평면, 바닥 물체(캔·병·팩), 재활용함 AprilTag를 찾는다.
  - `logicat_executor`: `/execute_pick`·`/execute_place`. 팔 IK로 집고 놓는다.
- `real.launch.py` 하나로 미션과 두 서버가 같이 뜬다.
- 상태 기계는 가짜 세계(가상 미로) 회귀 시험에서 찾은 문제를 고쳤다(12-04, 12-07).
  - 막혔을 때 회전 여유 만들기, 관측 무효화(물체를 놓쳤을 때 그 주변 바닥을 다시 보기), frontier 정리
  - 좁은 곳 곧게 접근, F30(함 태그·재질을 못 읽음) 정책
- 주행 자세를 관측 자세 `[0, −0.446, −1.072, 1.985]`로 바꿨다. bringup하면 팔이 이 자세로 간다.
- origin/main(원격조종 PR #10·#11)을 병합했다. 충돌은 없었다.

**실물에서는 아직 한 번도 돌려 보지 않았다.** 12-08 실물 시험도 하지 않았다. 시험 결과는 아래 "확인" 절에 있고 모두 PC(단위 시험·가짜 세계)에서 나온 것이다.

## 팀원 로봇에서 먼저 볼 것: `robot:=team` / `robot:=mine`

| 로봇 | bringup 인자 | 관절 영점 보정 |
|---|---|---|
| 팀원 로봇 | **생략**(기본 `robot:=team`) | joint1 +π/2, joint4 −0.733 |
| windforce08 로봇 | `robot:=mine` | 0 |

- 잘못 주면 팔이 90° 틀어진 자세로 간다. 팔을 받친 채 bringup tmux에서 Ctrl+C로 끈다.
- 문서 예시 명령에 `robot:=mine`이 있으면 그것은 windforce08 로봇용이다. 팀원 로봇에서는 빼야 한다.
- 실행기 IK 관절 한계는 두 로봇이 겹치는 구간이고, 관측 자세 같은 관절값은 URDF 기준이라 두 로봇에서 같다. 코드에 로봇 종류가 박힌 곳은 없다.

## 바뀐 것

| 영역 | 내용 |
|---|---|
| `logicat_mission` | 상태 기계·planning master 수정(아래 표), `launch/real.launch.py`(미션 + `/detect` + 실행기, `maze:=`, `hardware_only:=`), `config/maze.example.yaml`, 매개변수 예시 `config/real_detect.example.yaml`·`real_executor.example.yaml`, `mission.yaml` 실물 값(그리퍼 −0.003~0.0215, 함 태그 30/31/32 → can/plastic/paper) |
| `logicat_perception` (새) | `detect_server`: 뎁스 5프레임 중앙값 → jaw 마스크 → 바닥 RANSAC → 원통·상자 피팅 → 크기 규칙 분류. 태그는 OpenCV aruco(4.6·4.7+ 모두). 줄자 확인 도구 `detect_check`. 장면 저장 `save_dir` |
| `logicat_executor` (새) | `ik_executor`: 평면 4축 IK로 집기(접근·하강·닫기·확인·들기), 함 놓기(`bin_release_z`), 바닥 내려놓기 |
| description·moveit | 주행 자세 `arm_ready` = 관측 자세(SRDF `home`도 같음). `robot:=mine` joint3 하한 −1.08(관측 자세가 들어가게) |
| bringup | nav2 footprint 주석만(값은 그대로, 관측 자세의 팔·카메라는 차체 안). D435 기본 켬·Xbox 텔레옵은 PR #8로 main에 이미 있다 |
| sim | Isaac 뷰어 `--arm-pose`, 함 AprilTag 그림 30/31/32 |
| 문서·도구 | 팀원용 실물 가이드 `docs/real-robot-test-guide.md`, 실물 기동 순서(우리 로봇 값은 따로 뺌), 미션 흐름·상태 기계 설계·관측 무효화 설계·무작위 시나리오, 패키지 목록 14개. `tools/dev/real_estop.sh`가 미션이 부르는 Nav2 목표(`follow_path`·`backup`·`spin`·`drive_on_heading`)도 취소(Pi 쪽 예비 수단), 상태 기계 대시보드 `tools/dev/mission_dashboard.py`(비상 정지 버튼 포함) |
| main에서 | 원격조종 리더-팔로워, `tools/arm_homing.py`·`arm_pair.py`·`arm_torque.py`, VLA 문서(이 브랜치와 겹치는 파일 없음) |

### 상태 기계에서 바뀐 것

| 항목 | 바뀐 것 |
|---|---|
| F10 빈 스캔 | 들고 있으면 S2/S13, 기록된 물체가 있으면 S1(예전에는 E2로 끝남) |
| 함 태그 거리 | `bin_check_distance` 0.40 → 0.50 m |
| 회전 여유 | 회전 원 안에 기록된 물체가 있으면 계획 전에 전진·후진한다. 들고 있는데 앞이 막혔으면 뒤에 내려놓는다(X4·X5). 계획이 출발점에서 거절되면 곧게 움직여 자리를 만든다. 도착 뒤 회전할 자리도 미리 본다 |
| 곧게 접근 (z11) | 좁은 곳에서 계획 경로가 휘어 벽에 닿으면 제자리 회전 + 직진 접근을 한 번 시도한다(최대 0.8 m, Nav2 footprint 검사는 그대로) |
| 관측 무효화 | 물체를 잃은 자리(G2·C3·L5·L6·내려놓기 실패)의 coverage를 되돌린다. 무효화 영역의 frontier를 먼저 간다. 건너뜀 기록을 '못 감'(P4)과 '가 봄'(K4)으로 나눈다 |
| frontier | 벽과 거리를 둔다(`goal_clearance`), '가 봄'은 방향별로 센다 |
| 접근 방향 | 구석 물체는 몸이 들어가는 방향으로 맞춘다(`approach_turn_deg` 45). 다른 기록 물체도 피한다 |
| F30 정책 (b) | 함 태그·재질을 못 읽으면 한 번 더 본다(S17·L10·L11). 그래도 안 되면 멈춘다 |
| 주행 시야 | 주행 중 검출의 시야 다각형을 실제 팔 자세(`/joint_states`)로 고른다 |

새 매개변수는 모두 `logicat_mission/config/mission.yaml`에 있다.

## 실행

빌드(README와 같음, 새 패키지 두 개가 함께 빌드된다):
```bash
cd ~/waffle_mpx
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
colcon build --symlink-install --parallel-workers 2
source src/tools/lyrical_env.bash
```

가짜 세계(로봇·Nav2·Isaac 없이 미션 전체를 한 번 돈다, 약 3분, 도메인 88·localhost):
```bash
python3 src/logicat_mission/test/mission_flow_world.py --scenario p3
```
끝에 `PASS p3: DONE, placed 3/3, home True` 줄이 나오면 정상이다. 무작위 배치는 `--scenario p3_random --seed 7`이다.

실물 순서(팀원 로봇): **[docs/real-robot-test-guide.md](../real-robot-test-guide.md)**. Pi에 올릴 패키지, `robot` 인자 고르기, A–H 단계와 통과 기준, 잴 값, 비상 정지가 있다.
- 잰 값은 매개변수 예시를 저장소 밖에 복사해 넣는다: `logicat_mission/config/real_detect.example.yaml`(`tag_size` 등), `real_executor.example.yaml`(`bin_release_z` 등) → `real.launch.py detect_params:=… executor_params:=…`
- 부품을 하나씩 단독으로 시험하는 순서: [logicat_perception/README.md](../../logicat_perception/README.md) "실물 단독 시험 순서", [logicat_executor/README.md](../../logicat_executor/README.md)

상태 기계 시험 대시보드(선택, 가이드 D·H단계에서 씀, 빌드 불필요):
```bash
source src/tools/lyrical_env.bash; export ROS_DOMAIN_ID=<로봇 도메인>
python3 src/tools/dev/mission_dashboard.py --expect-domain <로봇 도메인>    # 브라우저 http://127.0.0.1:8765/
```
- 맨 위: 연결·도메인·상위/하위 상태, 큰 빨간 비상 정지, 미션 정지(`/hw/stop`).
  - 비상 정지는 `/estop`을 **확인 창 없이 즉시** 보낸다. 미션은 FAULT(H07)로 가서 모든 목표를 취소하고 바퀴 컨트롤러를 끈다. 원인을 치운 뒤 `/hw/reset`(고장 해제)으로 푼다.
  - 다른 버튼(`/hw/start`·`/hw/stop`·`/hw/reset`·`/mission/reset`)은 누를 때마다 확인 창이 뜬다. `--read-only`를 주면 이 버튼들이 빠지고 비상 정지만 남는다.
- 가운데: 상위 상태(H 고장 뜻·경고·배터리·H1–H7), 하위 상태(상태·단계·대상·물체 수), 상태 기계 그림.
- 아래: 가짜 세계에서 아직 안 지나간 경로, 코드 행 92개 체크, 전이 기록(`jsonl`로 저장).
- 확인(가짜 세계만, 실물·`hardware_only`에서는 안 써 봄)
  - p3_random 시드 7: DONE 3/3, 행 횟수가 가짜 세계 집계와 38/38 일치.
  - 버튼 5개 모두 해당 전이가 났다(`/estop` → H07 → `/hw/reset` 포함).
  - 시드 7 + `--bin-check-distance 0.9`에서 S17이 처음 실제로 나왔다(S17 → S14 F30 → R2).
- 자세한 것은 가이드 3절(대시보드)·5절(비상 정지)과 `tools/dev/README.md`에 있다.

## 확인

PC에서만 확인했다. 실물은 하지 않았다.

| 항목 | 결과 |
|---|---|
| 깨끗한 빌드 (build·install 없이 `/opt/ros/lyrical`만 불러 시작, 12-08) | 14 패키지, 1분 8초, rc 0. 경고는 vendor(`explore_lite`, `topic_based_ros2_control`)와 Lyrical `tf2_ros` 헤더 폐지 예고뿐, logicat 패키지 0 |
| 증분 빌드 (최종 병합 `7db91ab` 뒤) | rc 0, 14 패키지, logicat 경고 0. `real_*.example.yaml`·`detect_check` 설치 확인 |
| `colcon test` logicat_mission·executor·perception (`7db91ab`) | 176 통과 (coverage 21, floor_geometry 4, 상태 기계 104, turn_clearance 35, executor 5, perception 2) + `sim_mission_flow` xml 없음 1(알려진 문제) |
| `sim_mission_flow` (직접 실행, `7db91ab`) | 8/8 통과 |
| 저장소 `tests/` (`ea48576`) | 29 통과 (`test_branch_equivalence`는 torch 필요로 뺌) |
| 가짜 세계 회귀 14판 (origin/main 병합 직후 `ea48576`) | **14/14 PASS**: p3_hidden ×4, p3_random 시드 1–8, p3, p3_miss. 모두 DONE, 3/3 놓음, 집 복귀, 물체 들이받음 0 |
| 가짜 세계 (최종 병합 `7db91ab`) | p3 PASS, p3_hidden PASS (각 1판). `ea48576` 뒤에 바뀐 것은 문서·예시 yaml·`tools/dev`·logicat_perception뿐이다 |
| `rosdep check` | `teleop_twist_joy`만 noble 정의 없음(아래 알려진 문제) |
| 실물 | **12-08 실물 시험은 하지 않았다. 실물 미검증** |

## 실물 미검증 (팀원 로봇에서 처음 확인될 것)

- bringup 뒤 팔이 관측 자세로 가는지, joint3 −1.072 근처 기구 간섭이 없는지
- `/detect`: 실제 바닥에서 평면·잡음(12-02 흰 책상에서만 시험), 물체 3종 분류, 태그 판독 거리 0.50 m
- 실행기: IK 팔 길이·영점(TOOL 0.112)과 `PICK_VIEW_POSE`는 sim 값이다. 접근 자세에서 집게 끝 위치를 자로 확인해야 한다
- Nav2 `/backup`·`/drive_on_heading`(최소 0.10 m/s)·`/spin` 실제 동작. `backup:=false`는 행동 트리의 BackUp 복구만 빼고 미션이 부르는 `/backup`은 남는다는 것을 코드로만 확인했다
- 새 상태 기계 경로 L10·L11·곧게 접근·도착 뒤 회전은 가짜 세계 회귀에서 한 번도 지나가지 않았다(단위 시험만). S17은 대시보드 확인 때 `--bin-check-distance 0.9`로 한 번 지나갔다

## 팀원이 정할 것·잴 것

| 항목 | 지금 | 할 일 |
|---|---|---|
| 그리퍼 쥐는 힘 | 드라이버 기본 Goal Current 80 raw | 팀원 브랜치 `origin/feat/gripper-goal-current`(5ec07ac 드라이버 매개변수 `dxl_gripper_goal_current`, 2d919e2 도구)는 이 PR에 없다. **그리퍼 모터 Operating Mode가 5(전류 기반 위치)일 때만 효과가 있다.** 모드 4면 80 raw도 효과가 없다. 지금 드라이버로는 모드를 읽을 수 없다(OpenCR 제어표에 없음). 넣을지, 모드를 5로 바꿀지 정한다 |
| `tag_size` | 0.10 m 임시 | 인쇄한 함 태그의 검은 정사각형 바깥 한 변을 실물에서 재야 한다. `detect_params:=` 파일로 준다 |
| jaw 마스크 | windforce08 로봇 손목 카메라로 만든 것(12-02, 그리퍼 닫힘) | 팀원 로봇은 `logicat_perception/README.md` 0단계대로 저장 장면에서 확인하고, 어긋나면 `tools/make_jaw_mask.py`로 다시 만든다 |
| `bin_release_z` | 0.25 m 미확인 | 함 입구 높이. x 0.25 m에서 0.27 m까지 놓을 수 있다 |
| `grip.open_threshold` | 0.020(계산값) | 캔·병·팩을 쥐었을 때 `gripper_left_joint` 값 |
| `maze.yaml` | 예시만 | 미로 지도 위 `viewpoints`·`bin_poses`(·`home_pose`) |
| 운반 자세 앞 끝 (D16) | footprint 그대로 | 운반 자세에서 쥔 물체 앞 끝이 footprint 앞 0.100 m를 넘는지 잰다 |

## 알려진 문제

- `colcon test`에서 `sim_mission_flow`가 Failed로 나온다. 시험은 모두 통과하지만 `ament_add_test`가 결과 xml을 만들지 않기 때문이다. 실행 파일 `build/logicat_mission/sim_mission_flow`를 직접 돌려 확인한다.
- Ubuntu 24.04(noble)에서는 `rosdep`이 `teleop_twist_joy`를 찾지 못한다(Lyrical 대상은 26.04). 24.04 PC에서는 이 경고만 무시하면 된다.
- `tests/test_branch_equivalence.py`는 torch가 있어야 한다(main에도 같음, 이 PR과 무관).
- `/detect` 서버를 Ctrl+C로 끌 때 `RCLError` traceback이 찍힌다. 종료 순서 문제이고 동작에는 영향이 없다. 실행기도 종료 코드 구조가 같아 같은 traceback이 날 수 있다(확인 안 함).
- Isaac `sim/scene.py`·`sim/can_teacher_ik.py`는 옛 그리퍼 값(−0.010 / 0.019)이다. 화면 보기용이라 실물에는 영향이 없다.
- `docs/html/state-machine-changes.html`, `docs/mission-bin-first-plan.md`, `docs/html/mission-bin-first-status.html`은 12-04에 뺀 함 먼저 인터페이스를 아직 설명한다.

## 다음 할 일

- 대시보드를 `hardware_only`와 실물에서 확인한다.
- 미션 이벤트에 행 ID·동작 종류를 넣는다. 지금 대시보드는 로그 문구로 행을 센다.
- `HwState`에 "준비 안 됨" 상태가 없다.
- 문서 표에 없는 행 S16·P10·E5. `docs/html/state-machine-transitions.html`은 옛 판이다(S11–S17·L10–L12 빠짐).
- 대시보드의 "미검증 경로" 목록은 12-07 회귀 기준으로 고정된 목록이다.
- 그리퍼 Goal Current와 Operating Mode(위 "팀원이 정할 것").

## 커밋

`git log --no-merges --reverse origin/main..HEAD` (37개, 이 본문을 넣은 커밋 1개는 빠짐). 병합 커밋도 빠져 있다.

**12-04 (앞 5개 `01dc6cc`–`1728785`는 같은 내용이 PR #8로 main에 이미 있다. `9fee98a` 함 먼저 인터페이스는 `7c2df60` 병합 때 팀 정의로 통일하며 뺐다)**

- `01dc6cc` logicat_mission: 상위 상태 기계만 띄우는 hardware_only 옵션
- `ab7f413` bringup: Xbox 컨트롤러 텔레옵(xbox_teleop.launch.py)
- `db58f31` bringup: robot.launch.py에서 D435를 기본으로 켬
- `48e2784` 바닥 물체 검출: 물체의 긴 축 방향을 카메라 좌표로 낸다
- `1728785` 문서: 상태 기계 변경점(계획 vs 구현)과 전이표 HTML
- `36f0bba` 문서: 미션 운영 방식 변경 계획(함 먼저, 기록한 물체는 나중에 수거)
- `9fee98a` logicat_interfaces: define bin-first mission contract
- `c7c643a` 주행 자세: 기본(주행) 자세를 관측 자세로 바꿈
- `7646ee2` sim: Isaac 뷰어에 팔 자세 인자와 수거함 AprilTag 그림
- `357d7a1` logicat_mission: 무작위 시나리오 발견 1–4, 관측 무효화, 구석 물체 접근 방향
- `f3d7395` 문서: 미션 흐름·상태기계 설계·무작위 시나리오·관측 무효화 설계
- `700c3a1` gitignore: 에이전트끼리 공유하는 로컬 작업 현황 파일 제외
- `773b4b9` 문서: 12-04 작업 기록과 PR 본문(planning/bin-first-mission → main)
- `6f42f17` 문서: 작업 기록·PR 본문의 시험 시각 바로잡음(22:06)

**12-07**

- `31561ea` logicat_mission: frontier 정리(관측 무효화 2차)
- `e19a03a` fix(mission): make room to turn when a plan is refused at its start, frontier goals keep clear of walls, visited skips per heading and depth, late home pose
- `5af87fb` docs: HTML 문서를 docs/html/로 이동
- `4bdc1b9` feat(mission): real robot settings and launch (grip range, bin tags 30/31/32, real.launch.py, bring-up order)
- `593c01c` logicat_executor: IK stand-in for /execute_pick and /execute_place
- `f2848ec` feat(perception): minimal /detect action server (logicat_perception)
- `930cc65` fix(mission): straight approach when the plan to an object or a bin is refused past its start (z11)
- `fb98eef` docs: 실물 띄우는 순서에 /detect 카메라 토픽과 tag_size 임시값
- `17e1e90` docs(perception): 실물 단독 시험 순서 (README)
- `c38ddcd` logicat_executor: README real-robot step-by-step test (gripper, approach pose, pick, bin place, floor put-down), stop methods, values to measure
- `715dc56` fix(mission): real.launch.py gives the IK executor the mission's gripper values (grip_open 0.0215)
- `35fee26` feat(mission): F30 policy (b) — look once more, then stop; record D16 (user decisions 2026-12-07)
- `04c98b6` fix(mission): room to turn at the goal, approach headings keep off other recorded objects
- `81044e7` test(mission): fake worlds and code defaults use the real gripper values (open 0.0215, closed -0.003)
- `07e77e4` fix(description): robot:=mine joint3 lower limit -1.08 so the drive/observe pose fits
- `473cce0` logicat_executor: joint limits = overlap of robot:=team and robot:=mine
- `c9a4c75` docs: 12-08 real-robot test guide (step order, pass checks, values to measure)

**12-08**

- `6051e77` feat(perception): fit log per object, jaw mask size warning, save_dir capture, detect_check
- `c4dacbd` docs: package list with logicat_perception and logicat_executor (14 packages)
- `9cc4c80` docs: real-robot test guide for teammates' robots, parameter templates, e-stop for mission goals
- `c701f82` docs(real-robot guide): close the gripper before the /detect checks (jaw mask is for the closed jaw)
- `0aa0cb2` docs(real-robot guide): dashboard e-stop button publishes /estop at once, /hw/reset releases it, Pi real_estop.sh as the fallback
- `fcaab51` tools(dev): state machine test dashboard (mission_dashboard.py + .html), team-neutral docs

🤖 Generated with [Claude Code](https://claude.com/claude-code)
