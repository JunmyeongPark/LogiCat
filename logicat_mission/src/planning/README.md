# planning/ — Planning Master와 경로

헤더는 `include/logicat_mission/planning/`, 구현은 이 폴더에 있습니다.

| 파일 | 역할 | 설계 |
|---|---|---|
| `planning_master.{hpp,cpp}` | 노드 `planning_master`. 미션 상태 기계를 돌리고 모듈을 소유. **planning 블록의 구독·발행·액션 클라이언트·타이머를 모두 가짐**(master 규칙: 콜백은 저장만, 계산은 tick) | 1절, 9.2 |
| `target_planner.{hpp,cpp}` | 물체·재활용함·탐색 지점 목록, 다음 목표, 접근 자세. 상태 기계의 가드 질문(`MissionQueries`)에 답함 | 4.1 |
| `planning_io.hpp` | 모듈이 바깥에 부탁하는 일(`TrackGoal`·`ArmGoal` 보내기, `/detect` 요청, 타이머). `planning_master`가 구현 | – |
| `obstacle_grid.{hpp,cpp}` | 격자: map + LiDAR + camera 층, 주행용·회전용 패딩(**두 값은 실측**). 단위 시험 `test_obstacle_grid` | 계획 5-2 |
| `astar.{hpp,cpp}` | 주행 격자 위 8방향 A*. 오류 번호는 Nav2 ComputePathToPose와 같음(205 START_OCCUPIED 등) | 계획 5-3 |
| `path_planner.{hpp,cpp}` | 전진 경로: A* + 경로가 주행 격자에서 비었는지 검사 | 4.2 |
| `path_tracker.{hpp,cpp}` | control 창구(주행): `TrackGoal`(NORMAL+APPROACH, REVERSE, STRAIGHT, SPIN, STOP) 보내고 `TrackStatus`를 이벤트로. 주행 중 재검사, 막힘 감지, 회전 빼내기. 단위 시험 `test_control_window` | 4.3 |
| `robot_state.{hpp,cpp}` | 모듈이 같이 읽는 로봇 상태: `map → base_link`, 차체 정지 여부(`/odom`), 관절·그리퍼(`/joint_states`), `/scan`. 구독은 master가 하고 tick에서 넘겨줌 | – |
| `action_call.hpp` | action 목표 하나를 보내고 결과를 9.2.2 규칙대로 나눔(서버 없음·거부·남이 취소 → 오류, 취소·교체한 목표의 결과는 버림) | 9.2.2 |

모두 구현했습니다(2026-12-03). mock 미션 전체 시험이 통과했습니다(패키지 README "시험").

## planning_master 동작

```
/hw/state ──(RUN 진입·이탈)──▶ 이벤트 큐 ◀── 모듈 결과 (EventSink)
                                  │ 10 Hz tick
                                  ▼
                        MissionStateMachine::handle()
                                  │ Transition
                                  ▼
       취소가 필요하면 cancel_all() → /mission/events 발행 → enter(새 상태) → /mission/state 발행
```

- 모듈은 다른 스레드에서 결과를 보낼 수 있으므로, 결과는 큐에 넣고 tick에서 한꺼번에 처리합니다. tick 안에서는 기다리지 않습니다.
- `enter()`가 상태에 들어갈 때 할 일을 합니다. context의 `request_id`를 올리고, 그 상태의 모듈을 `start(request_id, …)`로 시작한 뒤 제한 시간(`timeouts.*`)을 겁니다.

  | 상태 | 진입 동작 |
  |---|---|
  | SEARCH | `search.start`. K1에서 왔으면 앞쪽 좁은 각도만 |
  | PATH_PLANNING | task의 목표 자세를 target_planner가 `attempt`로 다시 계산. `unstick` 표시가 있으면 회전 빼내기 뒤 경로 요청 |
  | PATH_TRACKING | RETREAT면 `BackUp`, 아니면 방금 받은 경로를 추종(물체·재활용함이면 마지막 0.30 m는 APPROACH) |
  | PICK, PLACE | `pick.start`, `place.start` |
  | FAULT | 모든 요청 취소(차체 정지), 들고 있으면 운반 자세·아니면 주행 자세로 팔 이동 → `RecoveryResult` |
  | DONE | 팔을 주행 자세로 |
- 제한 시간이 지나면 모든 요청을 취소하고 `<모듈>.timeout` 이벤트를 냅니다. 경로 추종은 max(30 s, 3 × 경로 길이 / 0.08 m/s)입니다.
- 운반 중(PATH_PLANNING·PATH_TRACKING) 그리퍼가 `grip.lost_time`(0.5 s) 넘게 닫힌 값이면 `GripLost`(G2)를 냅니다.
- 파라미터: `rate`(10 Hz), `objects_goal`(3), `limits.*`, `timeouts.*`, `target_planner.*`, `path_planner.*`, `path_tracker.*` 등. 전체 목록은 `config/mission.yaml`에 있습니다.

## Nav2 없이 (2026-12-09)

경로 계획·검사·추종·후진·회전에 Nav2를 쓰지 않습니다. 경로는 `grid` 위 A*, 바퀴 동작은 control(`logicat_control`)에 `TrackGoal`로, 팔은 `ArmGoal`로 맡깁니다. 토픽 이름은 `config/mission.yaml`의 `topics.*`에 있습니다. 위치는 localization(map_server + AMCL + 자이로 odom)의 TF를 읽습니다.

## target_planner

- 물체 목록(`FloorObject`: 종류, 세움·누움, 위치, 상태), 재활용함 목록(`RecycleBin`: 설정 또는 검출), 탐색 지점 목록(`target_planner.viewpoints`, x·y·yaw° 세 개씩)을 관리합니다.
- **접근 자세**는 물체가 바퀴축 앞 `reach_x`(0.16 m)에 오도록 서는 자세입니다. 팔이 joint1 축에서 0.22–0.29 m에 닿고, joint1 축이 `base_link` x = −0.092 m라서 바퀴축 앞 0.13–0.20 m가 됩니다. `reach_left`(기본 0)만큼 물체를 왼쪽에 두고 섭니다. VLA 집기는 닫힌 집게가 손목 영상 오른쪽 아래를 가려 종이팩·페트병을 정면에 두면 F20이 나서 0.035로 둡니다(2026-12-12, 집기 직전 확인 `pick.reach_left`도 같은 값). `attempt`가 늘면 접근 방향을 0°, +30°, −30°, +60°, −60° 순으로 바꿉니다.
- 방향마다 `approach_turn_deg`(45°)까지 5°씩 돌려, 몸체 + `approach_margin`이 벽·상자·라이다·다른 물체에 닿지 않는 방향을 찾습니다. 그 가운데 ① 그 자리에서 반 바퀴 돌 수 있고 계획기 목표가 주행 격자에서 빈 방향(`approach_turn_room`), ② 계획기 목표만 빈 방향(`set_reach_check`, 2026-12-11), ③ 처음 맞는 방향 순으로 고릅니다.
- 바닥 물체는 LiDAR(높이 0.132 m)에 안 보이므로 격자의 camera 층에 직접 칠합니다(`obstacle_objects()`, 반지름 `obstacle_radius` 0.05 m). 들고 있거나 넣은 물체, 지금 접근 중인 물체는 빠집니다.
- 목표 선택: CONFIRMED이고 종류가 정해졌고 UNREACHABLE이 아닌 물체 가운데 직선거리가 가장 가까운 것입니다(설계는 경로 길이. 미로가 작아 우선 직선거리).
- 종류가 정해지고 일부만 보인 것이 아니면 한 번 봐도 CONFIRMED입니다. 집기 직전에 다시 관측하므로 잘못 본 것은 C3에서 걸러집니다.
- 위치를 잃은 물체(옮겨짐·떨어짐, `mark_detected`)는 다시 보일 때까지 목표와 F11 후보에서 빠집니다.
- 재활용함: `bin_classes`·`bin_poses`로 설정하거나 search가 검출합니다. 재활용함 앞 `bin_distance`(0.25 m)에 그쪽을 보고 섭니다.

## path_planner

- 주행 격자(장애물 + 주행용 패딩) 위 8방향 A*로 계획합니다. 물체·함은 `approach_lead`(0.12 m) 앞까지 계획하고 직선을 붙입니다.
- 받은 경로를 `footprint_skip_start`(0.10 m) 뒤부터 주행 격자로 다시 검사합니다. 패딩이 몸 윤곽 검사를 대신합니다.
- 출발 제자리 회전을 지도 벽·라이다 칸으로 5°마다 검사합니다(`path_planner.start_turn`, 2026-12-11). 짧은 쪽이 닿으면 반대쪽으로 먼저 돌고(`pre_spin`), 양쪽 다 닿으면 `footprint_ok` false(충돌 0 m)로 내서 planning_master가 회전 공간을 먼저 만듭니다. 그래도 안 되면 경고만 남기고 갑니다([mission-flow.md](../../../docs/mission-flow.md) "출발 회전"). 기록된 바닥 물체도 봅니다(`start_turn.objects`): 한쪽만 물체를 쓸면 그대로 갈 때도 반대쪽으로 돌고, 양쪽 다 쓸면 `start_turn_hits_object()`로 알려 planning_master가 탐색 경유점은 건너뜁니다.
- 결과: `PlanResult` 이벤트(`path_found`, `footprint_ok`, `nav2_error`). 오류 번호는 Nav2와 같게 두어(205 START_OCCUPIED → 정책 D3) 상태 기계를 고치지 않았습니다.

## path_tracker

`TrackGoal` NORMAL에 `approach_distance`(0.30 m)를 넣어 보내면 control이 남은 경로를 보고 스스로 APPROACH로 바꿉니다. 다시 보낼 필요가 없습니다. `TrackStatus`의 `mode`로 지금 모드를 압니다.

| 모드 | 언제 | 속도 | 도착 허용 |
|---|---|---|---|
| NORMAL | 탐색 지점, 재활용함까지 대부분 | control 설정 | 0.25 m / 0.25 rad |
| APPROACH | 물체·재활용함 앞 마지막 0.30 m | 0.04 m/s | 0.02 m, 0.05 rad |
| RETREAT | 바닥에 내려놓은 뒤 후진 0.20 m | `TrackGoal` STRAIGHT −0.20 | – |

- **막힘 감지:** control이 움직이라고 명령 중인데(`TrackStatus.commanding`) collision_monitor 뒤 `/cmd_vel`이 2 s 넘게 0이면 `TrackStuck` 이벤트를 냅니다.
- **주행 중 재검사(K14):** 0.5 s마다 남은 경로를 검사하고, 2번 연속 막히면 STOP을 보내고 `PathBlocked`를 냅니다. NORMAL 모드는 주행 격자로, APPROACH 모드는 몸 사각형(여유 0)으로 봅니다. 끝의 직선 접근(`approach_lead`)은 빼고 봅니다.
- **출발 반대쪽 회전:** 계획기가 `pre_spin`을 주면 먼저 SPIN으로 그만큼 돌고 경로를 보냅니다. 회전이 실패하면 `PathBlocked`(K14)입니다.
- `unstick()`: 스캔에서 좌우(20–160°) 최근접 거리가 큰 쪽으로 `TrackGoal` SPIN(0.6 rad)을 보냅니다. 실패하면 반대쪽으로 한 번 더 하고, 그래도 안 되면 그대로 경로를 요청합니다.

## 모듈 공통 형태

모든 모듈(이 폴더의 path_planner·path_tracker와 `tasks/`의 search·pick·place)은 같은 모양입니다.

```cpp
Module(rclcpp::Node & node, EventSink sink);
void start(uint64_t request_id, ...);  // 비동기 시작. 결과는 sink(Event{..., request_id})로
void cancel();                          // 취소. 취소한 요청의 결과는 보내지 않음
```

결과 이벤트에는 반드시 받은 `request_id`를 넣습니다. 그래야 상태 기계가 지나간 요청의 결과를 거를 수 있습니다.
