# PR: planning/bin-first-mission → main

## 요약

무작위 시나리오에서 찾은 상태 기계 문제 4가지와 p3_hidden 실패를 고쳤고, 물체가 움직였을 때 탐색 지도를 되돌리는 "관측 무효화"를 1차로 넣었습니다. 빈손 주행 자세도 관측 자세로 바꿨습니다.

PR #8(state-machine) 병합 뒤의 main 위에 쌓은 브랜치입니다. 낮 커밋 5개(`01dc6cc..1728785`)는 같은 내용이 PR #8로 main에 이미 있습니다. 함 먼저 인터페이스(`9fee98a`)는 main 병합(`7c2df60`) 때 팀 정의로 통일하면서 뺐습니다. 그래서 실제 차이는 아래 변경뿐입니다(파일 44개).

## 변경

| 커밋 | 내용 |
|---|---|
| `c7c643a` 주행 자세 | 빈손 주행 자세 [0, −1.0, 0.7, 0.3] → 관측 자세 [0, −0.446, −1.072, 1.985] (xacro `arm_ready`, SRDF `home`, `arm_motion.hpp`, sim `ARM_READY`). 손목 D435가 바닥 x 0.10–0.79 m를 봅니다. `carry_pose`·`bin_look_pose`는 옛 자세 그대로입니다. nav2 footprint 값은 그대로입니다(새 자세는 차체 안). |
| `7646ee2` sim | Isaac 뷰어 `--arm-pose`, 함 정면 AprilTag 그림(30/31/32) |
| `357d7a1` logicat_mission | 무작위 시나리오 `p3_random`, 발견 1–4 수정, 관측 무효화, 구석 물체 접근 방향. 같은 파일에 섞여 있어 한 커밋입니다. |
| `f3d7395` 문서 | `mission-flow.md`, `state-machine-design.md`, `nav2-drive-modes.md`, 새 문서 `sm-scenario-random.md`, `coverage-invalidation-design.md` |
| `700c3a1` gitignore | 로컬 작업 현황 파일 `docs/WORKING-STATUS.local.md` 제외 |

### 상태 기계 변경

| 항목 | 바뀐 것 |
|---|---|
| F10(빈 스캔) | 들고 있으면 S2/S13, 기록된 물체가 있으면 S1로 갑니다(예전에는 E2로 끝남). |
| 함 태그 거리 | `bin_check_distance` 0.40 → 0.50 m |
| 집은 직후 | 물체 상태가 바뀌면 바로 장애물을 발행합니다. R1에서 접근 시도 번호를 초기화합니다. |
| 회전 여유 | 회전 원(0.333 m) 안에 기록된 물체가 있으면 경로 계획 전에 전진·후진합니다. 앞이 막혔고 들고 있으면 뒤에 내려놓습니다(새 행 X4·X5). |
| 관측 무효화 | G2·C3·L5·L6·내려놓기 실패에서 그 주변 coverage를 원 영역만큼 되돌립니다(`object_lost`, `forget_seen`). 다시 찾으면 CONFIRMED로 올립니다. |
| C13 | 재관측 때 카메라 실패(NoView)는 F12로 가고, 물체는 잃은 것으로 치지 않습니다. |
| 주행 시야 | 주행 중 검출의 시야 다각형을 `/joint_states` 팔 자세로 고릅니다. 예전에는 옛 운반 자세 시야로 칠해 보지 않은 바닥을 "봤음"으로 쳤습니다. |
| 접근 방향 | 구석의 물체는 지도에서 몸이 들어가는 방향으로 접근 방향을 맞춥니다(`approach_turn_deg` 45). |

새 매개변수는 `mission.yaml`에 있습니다: `turn_clearance.*`, `timeouts.clear_move`, `drive_on_heading_action`, `clear_speed`, `coverage.clear_margin`, `coverage.drive_view_pose`, `coverage.pose_tolerance`, `target_planner.lost_radius_*`, `carry_drop_x`, `approach_turn_deg`.

## 확인 (12-04 22:1x)

| 항목 | 결과 |
|---|---|
| `colcon build` (description, moveit_config, bringup, logicat_mission) | 통과 |
| `colcon test --packages-select logicat_mission` | 145개 중 실패 0. turn_clearance 22, coverage 16, 상태 기계 102, floor_geometry 4, sim_mission_flow 6 |
| sim_mission_flow 결과 파일 | 6개 모두 통과했지만 XML을 만들지 않아 `colcon test-result`에 오류 1로 나옵니다. origin/main에도 있는 문제입니다. |
| 가짜 세계 | p3, p3_miss, p3_random 시드 1–8 PASS, p3_hidden 8/8(고치기 전 1/4), 무작위 배치 33/40(작업 전과 같음) |
| 실물·Isaac 미션 | **미확인** |

## 리뷰할 때 볼 것

- **실물 미검증**: DriveOnHeading(최소 0.10 m/s)·BackUp 동작, 0.50 m에서 태그 판독, joint3 −1.072 근처 기구 간섭, 새 자세로 주행할 때 흔들림
- joint3 −1.072와 team 하한 −1.08의 여유는 0.008 rad뿐입니다. robot:=mine(−0.942)이면 자세가 잘립니다.
- 접근 방향 맞춤은 SLAM 지도만 봅니다(다른 바닥 물체·costmap 팽창은 안 봄).
- 문서 `state-machine-changes.html`, `mission-bin-first-plan.md`, `mission-bin-first-status.html`은 main 병합 때 뺀 함 먼저 인터페이스를 아직 설명합니다.

## 남은 일 (다음 PR)

- frontier: 작은 무효화 영역의 `min_frontier` 면제, `skipped_`를 K4(가 봄)·P4(못 감)로 나누기, 떨어뜨리기 시나리오
- 그리퍼 범위(−0.003~0.0225)와 `grip.closed` −0.010 불일치

작업 기록: [docs/work-record-2026-12-04.md](../work-record-2026-12-04.md)

🤖 Generated with [Claude Code](https://claude.com/claude-code)
