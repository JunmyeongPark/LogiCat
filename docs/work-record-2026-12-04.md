# 작업 기록 — 2026-12-04 (planning/bin-first-mission)

오늘 이 PC의 Claude 세션들이 `~/GIT/LogiCat/src`에서 한 작업을 브랜치 `planning/bin-first-mission`에 정리했습니다. 세션마다 남긴 자세한 기록은 로컬 파일 `docs/WORKING-STATUS.local.md`(git 밖)에 있습니다. 여기에는 팀이 알아야 할 결과만 적었습니다.

- 브랜치: `planning/bin-first-mission` (origin `36f0bba` → `700c3a1`, 빨리감기 push)
- 기준: 로컬 main `7c2df60` (origin/main `4c34965` = PR #8 병합). **main과 fair-eval에는 push하지 않았습니다.**
- PR 본문: [pr/PR_planning-bin-first-mission_2026-12-04.md](pr/PR_planning-bin-first-mission_2026-12-04.md)

## 1. 시간순 작업

| 시각 | 작업 | 결과 |
|---|---|---|
| 12:06–12:13 | 상위 SM 단독 모드(hardware_only), Xbox 텔레옵, D435 기본 켬, 물체 긴 축, 상태 기계 변경점 HTML, 함 먼저 계획 문서 | 커밋 `01dc6cc..36f0bba`. 같은 내용이 PR #8로 main에 들어가 있음 |
| 15:31 | 함 먼저 인터페이스 `9fee98a` | 17:10 origin/main 병합 때 팀 정의로 통일하면서 뺌(차이 없음) |
| 16:34 | 기본(주행) 자세 = 관측 자세 [0, −0.446, −1.072, 1.985], 실물 bringup 확인 | 커밋 `c7c643a` |
| 17:10 | origin/main(PR #8) 병합 | `7c2df60` |
| 17:15–17:35 | Isaac 미션 맵 뷰어, Isaac + Cartographer + RViz 실행 | 뷰어 수정은 커밋 `7646ee2`, `sim/scene.py` 손목 D435 판정은 `c7c643a` |
| 18:30 | 무작위 시나리오 `p3_random`, AprilTag 30/31/32 | 커밋 `357d7a1`, 문서 `f3d7395` |
| 19:50–21:16 | 시나리오에서 찾은 발견 1–4 수정 | 커밋 `357d7a1` |
| 21:15–21:35 | 관측 무효화 조사·설계·1차 구현 | 커밋 `357d7a1`, 설계 `docs/coverage-invalidation-design.md` |
| 21:17–21:50 | p3_hidden 실패 원인 2가지, 구석 물체 접근 방향 맞춤 | 커밋 `357d7a1` |
| 22:05–22:10 | 관리 세션: 모든 세션 종료 확인, 빌드·시험, 커밋 6개, push | 이 문서 |

## 2. 발견과 수정

| 번호 | 증상 | 원인 | 수정 |
|---|---|---|---|
| 발견 1 | 시드 5에서 0/3인 채 DONE | F10(빈 스캔) 분기가 들고 있는 물체·남은 물체를 안 봄 | 들고 있으면 S2/S13, 기록된 물체가 있으면 S1 |
| 발견 2 | 함 앞에서 F30 | 0.40 m에서는 태그가 화면 중앙에서 14.8° 아래에 있음. 함 위치가 6 cm 틀리면 시야 밖 | `bin_check_distance` 0.50 m |
| 발견 3 | 집은 직후 후진 실패(K10) 뒤 F40 | 방금 집은 물체의 옛 자리가 장애물로 0.5 s 남음, R1이 마지막 접근 방향만 반복 | 상태가 바뀌면 바로 장애물 발행, R1에서 시도 번호 초기화 |
| 발견 4 | 출발하며 돌 때 기록된 물체를 쓸고 감 | 몸 뒤 모서리 회전 반경 0.263 m 안의 물체를 아무도 안 봄 | `turn_clearance()`: 계획 전 전진·후진, 막혔으면 뒤에 내려놓기(X4·X5) |
| p3_hidden (A) | 병을 보고도 unreachable | 접근 방향 7개가 로봇 방위 기준이라 구석에서 모두 벽에 막힘 | `approach_heading()`: 지도에서 몸이 들어가는 방향으로 맞춤 |
| p3_hidden (B) | 구석 frontier가 사라짐 | 주행 중 시야를 옛 운반 자세 다각형(0.33–1.0 m)으로 칠함 | 팔 자세로 시야 다각형 선택(관측 무효화 작업에서 고침) |

## 3. 시험 결과 (22:06, 공유 build, `BUILD_TESTING=ON`)

| 시험 | 결과 |
|---|---|
| `colcon build` (description, moveit_config, bringup, logicat_mission) | 통과 |
| test_turn_clearance | 22/22 |
| test_coverage | 16/16 |
| test_mission_state_machine | 102/102 |
| test_floor_geometry | 4/4 |
| sim_mission_flow | 6/6 통과. 결과 XML을 만들지 않아 `colcon test-result`에는 오류 1로 잡힘(origin/main의 `ament_add_test` 문제) |
| 가짜 세계 (세션 기록) | p3, p3_miss, p3_random 시드 1–8 PASS, p3_hidden 8/8, 무작위 배치 33/40(작업 전과 같음) |
| 실물·Isaac 미션 | 미실행 |

## 4. 남은 일

- frontier: 작은 무효화 영역의 `min_frontier` 면제, `skipped_`를 K4(가 봄)·P4(못 감)로 나누기, `sim_mission_flow`에 떨어뜨리기 시나리오 추가
- 접근 방향 맞춤은 SLAM 지도만 봅니다(다른 바닥 물체·costmap 팽창은 안 봄).
- 실물 확인: DriveOnHeading(최소 0.10 m/s)·BackUp, 0.50 m에서 태그 판독, joint3 −1.072 근처 기구 간섭, 새 자세로 주행할 때 흔들림
- 문서 3개(`state-machine-changes.html`, `mission-bin-first-plan.md`, `mission-bin-first-status.html`)는 병합 때 뺀 9fee98a 인터페이스를 아직 설명합니다.
- 그리퍼 범위(−0.003~0.0225)와 `grip.closed` −0.010 불일치, Pi `nav2.yaml` footprint 옛 값
- `stash@{0}`(병합 전 미커밋 변경 백업)은 아직 남아 있습니다.
