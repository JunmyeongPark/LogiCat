# state/ — 상태 기계

헤더는 `include/logicat_mission/state/`, 구현은 이 폴더에 있습니다.

| 파일 | 역할 |
|---|---|
| `mission_types.hpp` | 공통 타입. 상태 이름, FAULT 코드 도움 함수, 미션 context(설계 9.1), 이벤트(설계 9.2.1), 모듈 결과 콜백 `EventSink` |
| `hardware_state_machine.{hpp,cpp}` | 상위 상태 기계 노드 `hardware_state_machine` (IDLE / RUN / FAULT) |
| `mission_state_machine.{hpp,cpp}` | 하위 상태 기계 `MissionStateMachine`. ROS를 쓰지 않는 순수 로직 |

## 하드웨어 상태 기계

로봇이 안전하게 움직일 수 있는 상태인지 판단합니다. Wi-Fi가 끊겨도 동작하도록 Pi에서 돕니다. 전이는 설계 9.3절 H1–H7입니다.

| 상태 | 뜻 | 나가는 법 |
|---|---|---|
| IDLE | 준비됨. 미션은 멈춰 있음 | `/hw/start` → RUN(감시 항목이 모두 정상이고 준비됐을 때만) |
| RUN | 미션 진행 허용 | `/hw/stop` → IDLE, 감시 위반 → FAULT |
| FAULT | 고장. 래치됨 | 원인이 사라진 뒤 `/hw/reset` → IDLE |

감시 항목(파라미터는 `config/mission.yaml`의 `hardware_state_machine`):

| 항목 | 고장 조건 | 코드 | 언제 보나 |
|---|---|---|---|
| 토픽(`watch`) | `watch_timeout`(0.5 s) 넘게 메시지 없음 | H05 | 항상 |
| 배터리 | `battery.window`(10 s) 중앙값 < `fault_v`(11.0 V). `warn_v`(11.2 V) 미만은 경고만 | H04 | 항상 |
| 컨트롤러 | `controllers.required` 중 하나라도 active가 아님 | H05 | 항상 |
| 비상 정지 | `/estop`(`std_msgs/Empty`) 수신 | H07 | 항상, 리셋까지 유지 |
| 위치 추정 | `map → odom`이 `max_age`(0.5 s)보다 오래됨, 또는 `max_future`(0.2 s)보다 미래(시계 차이) | H06 | 시작할 때와 RUN |
| 손목 카메라 | 미션이 SEARCH·PICK·PLACE일 때 카메라 토픽이 `camera.timeout` 넘게 끊김 | H03 | RUN (지금 `camera.enabled: false`) |
| 미션 | `/mission/state`가 FAULT이고 `recoverable == false` | 미션의 코드 | RUN |

- **한 번도 받은 적 없는 항목은 "준비 안 됨"입니다.** 시작은 거부하지만 고장으로 보지는 않습니다. 그래서 bringup보다 먼저 띄워도 됩니다.
- **FAULT에 들어가면** `cancel_actions`의 모든 action 목표를 취소하고, `diff_drive_controller`를 꺼서 바퀴를 세웁니다(끌 때 속도 0으로 멈춤). 팔은 토크를 유지합니다. 물체를 들고 있을 수 있어서 접지 않습니다.
- **리셋은** 감시 항목이 정상인지 확인하고 바퀴 컨트롤러를 다시 켠 뒤 IDLE로 갑니다. 하나라도 비정상이면 거부하고, 응답 `message`에 이유를 적습니다.
- 모든 전이는 `/mission/events`(`machine = MACHINE_HARDWARE`)에 남습니다. 이유는 `H1: /hw/start`처럼 행 ID로 시작합니다. 거부(H2 시작 거부, H7 리셋 거부)도 이벤트로 남기며, 상태가 그대로라 `from_state == to_state`입니다. H4·H5는 fault가 미션의 복구 불가(`mission unrecoverable: ...`)뿐이면 H5, 감시 위반이 하나라도 있으면 H4입니다(`fault_row()`).
- **준비 안 됨**은 `HwState.warnings`에 `not ready: <항목>`(`kNotReadyPrefix`)으로 나옵니다. IDLE에서는 시작을, FAULT에서는 리셋을 막는 항목입니다. 인터페이스를 바꾸지 않으려고 경고 칸에 접두사로 넣었습니다.

## 미션 상태 기계

`MissionStateMachine::handle(Event)`가 이벤트 하나를 받아 전이표의 한 행을 적용하고, 적용한 전이(`Transition`: 이전·다음 상태, 행 ID, 이유, 취소 여부)를 돌려줍니다. 맞는 행이 없으면 `std::nullopt`입니다.

- **ROS를 쓰지 않습니다.** 그래서 단위 시험에서 이벤트를 넣고 결과 상태를 확인할 수 있습니다.
- **가드에 필요한 질문은 `MissionQueries` 인터페이스로 받습니다.** 예: "집을 물체가 있나", "재활용함 위치를 아나", "그리퍼가 무언가를 쥐고 있나". 실제로는 `TargetPlanner`가 답하고, 시험에서는 가짜 구현으로 답합니다.
- **지나간 요청의 결과는 버립니다**(설계 9.2.2 규칙 1). 모듈 이벤트의 `request_id`가 context의 `request_id`와 다르면 무시합니다.
- 상태에 들어갈 때 할 일(모듈 시작)은 여기가 아니라 `PlanningMaster::enter()`가 맡습니다.

구현 현황:

| 상태 | 전이 행 | 상태 |
|---|---|---|
| 전체 | G1 상위 RUN 이탈, G2 운반 중 떨어뜨림, G3 리셋 | 구현 |
| WAIT | W1–W3 | 구현 |
| SEARCH, PATH_PLANNING, PATH_TRACKING, PICK, PLACE, FAULT | S1–S17, P1–P10, K1–K14, C1–C13, L1–L12, R1–R4 | 구현 (D1–D8 제안대로) |
| 집 복귀 | E1, E2, E4, E5 (E3 없음) | 구현 |
| 바닥에 내려놓기(바꿔 들기·회전) | X1–X5 | 구현 |

- 재시도 한도는 `MissionLimits`(파라미터 `planning_master.limits.*`)입니다. 횟수가 한도보다 작으면 한 번 더 시도합니다.
- R2–R4(복구 불가)는 FAULT에 머물고 `Transition::run_entry = false`라 복구를 다시 하지 않습니다.
- 시험: `test/test_mission_state_machine.cpp`(gtest 104개, 2026-12-09). 시험 이름이 행 ID로 시작합니다. 상위 상태기계의 H4·H5 구분과 준비 안 됨 접두사는 `test/test_hardware_rows.cpp`.
- 행이 없는 동작(곧게 이동 후 재계획, 계획 전 비키기 등)은 `PlanningMaster::report_action()`이 로그와 함께 `/mission/events`에 `act/<종류>: <설명>`(`from == to`)으로 남깁니다. 전이가 아니라서 행 수에는 들어가지 않습니다.
- S10(2026-12-03 추가): search 결과에 H 코드(H03 카메라 끊김)가 오면 F90으로 바꾸지 않고 그 코드로 FAULT에 가서 복구하지 않습니다(9.2.2 규칙 5).

### 행을 하나 구현하는 법

1. 설계 9.2.3절에서 행을 고릅니다. 예: `S7 | search.result | fault F12 | fault F12 | FAULT`
2. 해당 상태의 함수(`handle_search` 등)에 이벤트와 가드를 그대로 옮깁니다.
   ```cpp
   if (e.type == EventType::SearchResult && e.fault.code == FaultCode::F12_CAMERA_POSE_INVALID) {  // S7
     ctx_.fault = e.fault;
     return go(MissionState::FAULT, "S7", "camera pose invalid");
   }
   ```
3. 행 ID를 주석과 `go()`의 두 번째 인자에 적습니다. `/mission/events`와 로그에 그대로 남습니다.
4. `test/test_mission_state_machine.cpp`에 같은 행 ID로 시작하는 시험을 추가합니다. 행을 바꿨는데 시험이 그대로 통과하면 시험이 그 행을 실제로 지나가는지 확인하세요.
