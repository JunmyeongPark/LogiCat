# planning/ — Planning Master와 경로

헤더는 `include/logicat_mission/planning/`, 구현은 이 폴더에 있습니다.

| 파일 | 역할 | 설계 |
|---|---|---|
| `planning_master.{hpp,cpp}` | 노드 `planning_master`. 미션 상태 기계를 돌리고 모듈을 소유 | 1절, 9.2 |
| `target_planner.{hpp,cpp}` | 물체·재활용함·탐색 지점 목록, 다음 목표, 접근 자세. 상태 기계의 가드 질문(`MissionQueries`)에 답함 | 4.1 |
| `path_planner.{hpp,cpp}` | 전진 경로: Nav2 `ComputePathToPose` + 경로 위 footprint 검사 | 4.2 |
| `path_tracker.{hpp,cpp}` | 경로 추종: Nav2 `FollowPath`에 주행 모드 전달, 후진은 `BackUp`, 막힘 감지 | 4.3 |

planning_master 외에는 아직 뼈대입니다. 아래 target_planner·path_planner·path_tracker 설명은 구현할 동작입니다(설계 기준).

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
- `enter(state)`가 상태에 들어갈 때 할 일을 합니다. context의 `request_id`를 올리고, 그 상태의 모듈을 `start(request_id, …)`로 시작합니다. **아직 TODO**이고, 설계 9.2.3의 "진입" 설명대로 채웁니다.
- 파라미터: `rate`(10 Hz), `objects_goal`(3), `limits.*`, `target_planner.*`, `path_planner.*`, `path_tracker.*`

## Nav2와 맞출 이름

path_planner·path_tracker가 부르는 Nav2 action·서비스·플러그인 id와 토픽은 코드에 박지 않고 `config/mission.yaml`의 `path_planner.*`, `path_tracker.*`에서 읽습니다. Nav2 쪽 이름은 `turtlebot3_manipulation_bringup/config/nav2.yaml`에 있고 `planning/path-planner` 브랜치에서 고칩니다. 이름을 바꾸면 두 파일을 같이 바꿉니다. 목록과 Nav2 쪽에 아직 없는 항목은 설계 4.7절에 있습니다.

## target_planner

- 물체 목록(`FloorObject`: 종류, 세움·누움, 위치, 상태), 재활용함 목록(`RecycleBin`: 설정 또는 검출), 탐색 지점 목록(`target_planner.viewpoints`, x·y·yaw° 세 개씩)을 관리합니다.
- **접근 자세**는 물체가 바퀴축 앞 `reach_x`(0.16 m)에 오도록 서는 자세입니다. 팔이 joint1 축에서 0.22–0.29 m에 닿고, joint1 축이 `base_link` x = −0.092 m라서 바퀴축 앞 0.13–0.20 m가 됩니다. `attempt`가 늘면 접근 방향을 0°, +30°, −30°, +60°, −60° 순으로 바꿉니다.
- 지금 목표가 아닌 바닥 물체는 LiDAR(높이 0.132 m)에 안 보입니다. 밟지 않도록 비용 지도에 장애물로 넣는 것도 이 모듈의 일입니다(TODO).
- 구현됨: 탐색 지점 읽기, `viewpoints_left`, `viewpoint_task`. 나머지는 TODO.

## path_planner

- 지금 Nav2 플래너는 NavFn입니다. 로봇을 점으로 계획하므로, 받은 경로 위 자세마다 footprint(`nav2.yaml`)를 돌려 비용 지도와 겹치는지 다시 검사합니다.
- 결과: `PlanResult` 이벤트(`path_found`, `footprint_ok`, `nav2_error`). 로봇이 장애물 칸 위에 있다는 오류(START_OCCUPIED)는 정책 D3으로 따로 처리합니다.
- Smac State Lattice로 바꿀 예정입니다(3 cm 동작 조각 파일 준비 중). 바뀌어도 이 모듈의 입출력은 그대로입니다.

## path_tracker

주행 모드는 `FollowPath` 목표의 `controller_id`, `goal_checker_id`, `progress_checker_id`로 Nav2에 전달합니다.

| 모드 | 언제 | 속도 | 도착 허용 |
|---|---|---|---|
| NORMAL | 탐색 지점, 재활용함까지 대부분 | 0.08 m/s | 0.25 m |
| APPROACH | 물체·재활용함 앞 마지막 0.30 m | 0.04 m/s | 0.02 m, 0.05 rad |
| RETREAT | 집기·놓기 뒤 후진 0.20 m | 0.05 m/s (Nav2 `BackUp`) | – |

- **막힘 감지:** MPPI 출력(`/cmd_vel_nav`)은 0이 아닌데 실제 명령(`/cmd_vel`)이 2 s 넘게 0이면 `TrackStuck` 이벤트를 냅니다. 충돌 감시가 MPPI의 선택을 계속 막는 교착으로, 2026-12-02 실물 녹화에서 확인한 패턴입니다.
- `unstick()`: 스캔과 footprint로 돌 수 있는 방향을 계산해 그쪽으로 회전합니다(TODO).

## 모듈 공통 형태

모든 모듈(이 폴더의 path_planner·path_tracker와 `tasks/`의 search·pick·place)은 같은 모양입니다.

```cpp
Module(rclcpp::Node & node, EventSink sink);
void start(uint64_t request_id, ...);  // 비동기 시작. 결과는 sink(Event{..., request_id})로
void cancel();                          // 취소. 취소한 요청의 결과는 보내지 않음
```

결과 이벤트에는 반드시 받은 `request_id`를 넣습니다. 그래야 상태 기계가 지나간 요청의 결과를 거를 수 있습니다.
