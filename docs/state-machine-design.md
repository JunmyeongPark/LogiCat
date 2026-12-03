# State Machine 설계

작성일: 2026-12-03. 상태: 1차안(코드 작성 전). 상태 줄 형식과 FAULT 코드는 팀원 초안(`origin/sim/assets`의 `docs/state-machine-and-narration.md`)을 따른다(7절).

미션: 실물 미로(약 2 × 2.3 m) 바닥에 무작위로 놓인 물체 3개를 찾아 집고, 재질에 맞는 재활용함에 넣는다. 주행·SLAM은 LiDAR만 쓰고, 물체 인식·집기는 손목 D435를 쓴다.

## 1. 구성

두 층으로 나눈다. 안전 판단(상위)은 Wi-Fi가 끊겨도 동작해야 하므로 Pi에서 돌리고, 무거운 인식·정책은 PC에서 action 서버로 제공한다.

```
[Pi] hw_supervisor      상위 SM: IDLE / RUN / FAULT
        │ RUN일 때만 enable
[Pi] planning_master    하위 SM(Mission). 모듈은 노드가 아니라 클래스
        ├ target_planner   다음 목표 선택, 접근 자세 계산, 물체·재활용함 목록 관리
        ├ path_planner     전진 경로(Nav2 planner) / 후진 경로(짧은 직선 후퇴)
        ├ path_tracker     Nav2 FollowPath에 경로와 주행 모드 전달, 막힘 감지
        ├ search           팔 joint1 회전 스캔 → 물체·재활용함 검출 요청
        ├ pick             집기 가능 검사 → 집기 실행기 호출 → 확인
        └ place            놓기 가능 검사 → 놓기 실행기 호출 → 확인
[PC] perception          바닥 물체 검출(tools/floor_objects.py 계열), 재질 판정(언어 경로)
[PC] pick/place 실행기   SmolVLA 정책 또는 IK 스크립트. 같은 action 인터페이스로 교체
[Pi] Nav2                planner_server, controller_server(MPPI), behavior_server(BackUp), collision_monitor
```

- `planning_master`는 C++ rclcpp 노드 하나다. FSM은 10 Hz 타이머에서 한 번씩 진행(tick)하고, 오래 걸리는 일은 모두 비동기 action으로 요청한 뒤 결과를 다음 tick에서 확인한다. tick 안에서 기다리지 않는다.
- 상태가 바뀔 때마다 `/mission/events`에 (시각, 이전 상태, 다음 상태, 이유)를 남긴다. 실험 기록과 디버깅의 기준 로그다.

## 2. 상위 SM (hardware)

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> RUN: /hw/start, 점검 통과
    RUN --> IDLE: /hw/stop
    RUN --> FAULT: 감시 항목 위반 또는 하위 SM 복구 불가
    IDLE --> FAULT: 감시 항목 위반
    FAULT --> IDLE: 원인 해소 + /hw/reset
```

| 상태 | 하는 일 |
|---|---|
| IDLE | 컨트롤러 active, 팔은 주행 자세, 속도 0. 하위 SM 비활성 |
| RUN | 하위 SM 활성. 감시 항목을 계속 확인 |
| FAULT | 래치. Nav2·팔 목표를 모두 취소하고 `diff_drive_controller`를 비활성화해 바퀴를 세운다. 팔은 토크를 유지한다(물체를 든 채일 수 있어 접지 않는다). 원인이 사라져도 `/hw/reset` 전에는 나가지 않는다 |

감시 항목(파라미터, 초기값은 실물 측정 기반. 코드는 7절):

| 항목 | FAULT 조건 | 비고 |
|---|---|---|
| 배터리 | `/battery_state` 10 s 중앙값 < 11.0 V. 11.2 V 미만은 경고만 | 방전 곡선 측정 전 임시값 |
| `/scan` | 0.5 s 무수신 | 정상 10 Hz |
| `/odom`, `/joint_states` | 0.5 s 무수신 | 정상 약 21 Hz. 끊기면 OpenCR 통신 문제(방전 증상) |
| 컨트롤러 | `diff_drive_controller`, `arm_controller` 중 하나라도 active 아님 | controller_manager 조회 |
| `map → odom` | 0.5 s 넘게 갱신 없음 | Cartographer(PC)가 50 Hz로 보냄. Wi-Fi 지연 |
| PC–Pi 시각 차 | 0.2 s 초과 | 시계가 0.19 s 틀어져 좌표 변환이 무너진 사례 있음 |
| 비상 정지 | `/estop` 수신 | |
| 모터 | DYNAMIXEL 무응답(H01), 과부하·과열 오류 비트(H02) | 드라이버가 알려 줘야 함 |
| 손목 카메라 | 컬러·뎁스 1 s 무수신(H03). RUN 중 search·pick 단계에서만 | |
| 하위 SM | `MissionState`가 복구 불가 FAULT | |

## 3. 하위 SM (Mission)

PATH_PLANNING과 PATH_TRACKING은 물체·재활용함·탐색 지점에 공통으로 쓴다. 그래서 하위 SM은 **현재 작업(task)** 을 들고 다니고, 도착 뒤 다음 상태를 task 종류로 정한다.

```
task = { kind: SEARCH_VIEWPOINT | OBJECT | BIN | RETREAT, target_id, goal_pose, attempts }
```

```mermaid
stateDiagram-v2
    [*] --> WAIT
    WAIT --> SEARCH: 상위 SM RUN
    SEARCH --> PATH_PLANNING: 목표 선택(OBJECT) / 못 찾음(다음 SEARCH_VIEWPOINT)
    SEARCH --> DONE: 탐색 지점 소진
    PATH_PLANNING --> PATH_TRACKING: 경로 생성
    PATH_PLANNING --> SEARCH: 재시도 초과, 목표를 도달 불가로 표시
    PATH_TRACKING --> PICK: 도착, task=OBJECT
    PATH_TRACKING --> PLACE: 도착, task=BIN
    PATH_TRACKING --> SEARCH: 도착, task=SEARCH_VIEWPOINT
    PATH_TRACKING --> PATH_PLANNING: 막힘·시간 초과(재계획) / 도착, task=RETREAT(다음 task로)
    PICK --> PATH_PLANNING: 성공 → RETREAT 후 BIN
    PICK --> SEARCH: 재시도 초과
    PLACE --> SEARCH: 성공, 남은 물체 있음
    PLACE --> DONE: 성공, 목표 개수 달성
    PATH_TRACKING --> FAULT: 재계획 초과
    PLACE --> FAULT: 재시도 초과
    FAULT --> SEARCH: 복구 가능
    DONE --> [*]
```

WAIT와 DONE은 전이를 단순하게 하려고 추가했다(WAIT: 상위 SM이 RUN이 될 때까지, DONE: 목표 개수 달성 또는 탐색 지점 소진).

| 상태 | 들어올 때 | 성공 | 실패 처리 (횟수는 파라미터) |
|---|---|---|---|
| SEARCH | 팔을 관측 자세로 | 집지 않은 물체 1개 이상 → target_planner가 고른 OBJECT task | 스캔 1회분에서 못 찾음 → 다음 SEARCH_VIEWPOINT. 지점 소진 → DONE(찾은·넣은 개수 보고) |
| PATH_PLANNING | task의 목표로 경로 요청 | 경로 → PATH_TRACKING | 접근 방향을 바꿔 3회 → 목표를 UNREACHABLE로 표시하고 SEARCH |
| PATH_TRACKING | task에 맞는 주행 모드로 경로 전달 | 도착 → task 종류로 분기 | 막힘·시간 초과 → 재계획 2회 → FAULT |
| PICK | 차체 정지 확인 | 잡힘 확인 → RETREAT task → BIN task | 잡기 불가(F20) → 접근 방향을 바꿔 PATH_PLANNING. 잡기 실패(F21) → 3회 재시도 → 그 자리에서 SEARCH |
| PLACE | 들고 있는지 확인 | 놓음 확인, 넣은 개수 +1 | 1회 재시도 → FAULT |
| FAULT | 이유 기록, 진행 중 action 취소 | 복구 가능하면 팔을 주행 자세로 돌리고 SEARCH | 복구 불가(하드웨어 원인, 들고 있는 물체를 놓지 못함 등) → 상위 SM FAULT |

## 4. 모듈

### 4.1 target_planner

목록 관리:

| 대상 | 필드 | 출처 |
|---|---|---|
| 물체 | id, 종류(can/bottle/carton/unknown, 분류기 이름과 같음), 세움/누움, `map` 위치, yaw, 높이, 신뢰도, 상태(DETECTED/CONFIRMED/PICKED/PLACED/UNREACHABLE), 시도 횟수 | search 검출 |
| 재활용함 | 종류(can / plastic: bottle / paper: carton), `map` 위치·방향, 출처(config/detected) | 설정 파일에 좌표가 있으면 그것, 없으면 search 검출. 둘 다 지원 |
| 탐색 지점 | `map` 위치·방향 목록 | 설정 파일. 미로 지도에 맞춰 정함 |

목표 선택: CONFIRMED 상태이고 UNREACHABLE이 아닌 물체 중 경로 길이가 가장 짧은 것. 같은 물체에 새 검출이 들어오면 종류가 같고 5 cm 안이면 같은 물체로 합친다. unknown은 가까이 가서 다시 관측한 뒤(F11) 정한다.

접근 자세 계산이 이 모듈의 핵심이다.
- 팔이 닿는 거리: joint1 축에서 0.22–0.29 m(시뮬 기준). joint1 축은 `base_link` x = −0.092 m에 있으므로, 물체가 **바퀴축 앞 0.13–0.20 m**에 오도록 선다. 기본 목표는 가운데 0.16 m.
- 몸 윤곽 앞 끝이 +0.100 m라서 물체는 윤곽 앞 3–10 cm에 온다. Nav2 기본 도착 허용(0.25 m)으로는 맞출 수 없어서 마지막 구간은 path_tracker의 APPROACH 모드로 간다.
- 접근 방향: 기본은 현재 위치에서 물체를 향하는 방향. 실패하면 ±30°, ±60°로 바꿔 다시 계산한다.

지금 목표가 아닌 물체는 LiDAR(높이 0.132 m)에 보이지 않는다. 밟지 않도록 target_planner가 검출된 다른 물체를 `PointCloud2`(`/floor_objects/obstacles`)로 내고, Nav2 비용 지도의 obstacle layer 관측원으로 추가한다(표시만, 지우기 없음).

### 4.2 path_planner

| 경로 | 방법 |
|---|---|
| 전진 | Nav2 `ComputePathToPose`(planner_server). 지금은 NavFn, 몸 윤곽을 아는 Smac State Lattice로 바꿀 예정(3 cm 동작 조각 파일 준비 중) |
| 후진(RETREAT) | 집기·놓기 뒤 물체·벽 앞에서 빠져나오는 짧은 직선. 기본 0.20 m, 0.05 m/s. LiDAR가 후방 ±19°를 못 보므로 비용 지도에 남은 정보로만 검사한다. 실행은 Nav2 `BackUp`(충돌 검사 포함) |

- 입력 비용 지도 = Cartographer 지도(정적 층) + 실시간 `/scan`(장애물 층) + 위 바닥 물체 점군 + 부풀림.
- 전진 경로를 받으면 몸 윤곽(`nav2.yaml` footprint)으로 경로 위 자세를 한 번 더 검사한다. NavFn은 로봇을 점으로 계획하므로 이 검사가 필요하다.
- 계획 시간 제한 1 s(파라미터). 실패 코드는 그대로 SM에 넘긴다(START_OCCUPIED, GOAL_OCCUPIED, NO_VALID_PATH 등).

### 4.3 path_tracker

"controller에 state 전달"은 `FollowPath` 목표의 `controller_id`, `goal_checker_id`, `progress_checker_id`로 한다. 모드마다 Nav2 쪽에 설정을 하나씩 둔다.

| 모드 | 언제 | controller | goal checker | progress checker |
|---|---|---|---|---|
| NORMAL | 탐색 지점, 재활용함까지 대부분 | MPPI 0.08 m/s, 0.4 rad/s | 0.25 m / 0.25 rad | 20 s에 0.5 m 또는 회전 |
| APPROACH | 물체·재활용함 앞 마지막 0.3 m | MPPI 0.04 m/s | 0.02 m / 0.05 rad | 20 s에 0.05 m 또는 회전 |
| RETREAT | 후진 | Nav2 `BackUp` | – | – |

- 진척 판정은 제자리 회전도 진척으로 센다(좁은 곳 회전이 20 s를 넘겨 실패한 사례).
- 막힘 감지: MPPI 출력(`/cmd_vel_nav`)은 0이 아닌데 실제 명령(`/cmd_vel`)이 2 s 넘게 0이면 막힘. 충돌 감시가 MPPI가 고른 방향을 계속 막는 교착이다. 감지하면 스캔과 몸 윤곽으로 돌 수 있는 방향을 계산해 그쪽으로 회전시킨 뒤 재계획을 요청한다.
- 결과: 도착 / 막힘 / 시간 초과 / Nav2 오류 코드.

### 4.4 search (ARM)

1. 팔을 관측 자세로 옮긴다(팀 실험에서 정한 자세. 그리퍼 닫음).
2. joint1을 −60°, −30°, 0°, +30°, +60°(파라미터)로 차례로 돌리며, 단계마다 0.5 s 멈춘 뒤 PC 인식에 `Detect` 요청.
3. 검출 결과(카메라 좌표)를 TF로 `map` 좌표로 바꿔 target_planner에 넘긴다. 재활용함 좌표가 설정에 없으면 재활용함 검출도 같이 요청한다.
4. 끝나면 팔을 주행 자세로 돌린다. search 중에 차체는 움직이지 않는다.

**선행 과제: 손목 카메라 41° 불일치.** 관측 자세에서 카메라 광축이 URDF 계산으로는 수평 아래 15.2°, 실제 뎁스 바닥으로는 56.7°다([실험 보고서](wrist-camera-experiment-2026-12-02.md)). 이대로 카메라 좌표를 `base_link`로 바꾸면 바닥 물체가 약 24 cm 앞, 33 cm 위 공중에 찍힌다.
- 원인 범위: URDF로 41°를 관절마다 넣어 보면 joint2·3 영점이면 카메라 높이가 0.42–0.43 m, joint4 영점이면 0.46 m, 브래킷·카메라 장착 각도면 약 0.50 m가 된다. 실측 높이 0.48 m는 joint2·3로는 설명되지 않는다. **joint4 영점 또는 브래킷 각도** 쪽을 먼저 본다.
- 가려내는 시험: 관측 자세에서 joint4만 여러 각도로 돌리며 뎁스 바닥 평면의 기울기와 높이를 기록한다. 기울기 변화가 관절 변화와 1:1인지(부호·배율), 높이 변화가 joint4 회전 중심 모델과 브래킷 모델 중 어느 쪽에 맞는지로 가린다.
- 바로 쓸 수 있는 우회: search는 매 프레임 뎁스로 바닥 평면을 맞추므로, 카메라의 높이·pitch·roll은 바닥 평면에서 직접 얻는다. FK에서는 joint1과 차체 위치로 정해지는 yaw·x·y만 쓴다. 원인을 고치기 전에도 물체를 `base_link`·`map`에 놓을 수 있다.

### 4.5 pick

집기 가능 검사(하나라도 아니면 실행하지 않음):
- 물체가 바퀴축 앞 0.13–0.20 m, 좌우 ±0.05 m 안(다시 관측해서 확인)
- 차체 정지(`/odom` 속도 < 0.005 m/s, 0.01 rad/s가 0.5 s 이상)
- 그리퍼가 비어 있음
- 재질이 판정됨(언어 경로 결과)
- 뎁스 유효(물체 영역의 유효 픽셀 비율)

실행: `ExecutePick` action을 호출한다. 서버는 SmolVLA 정책 또는 IK 스크립트이고, `planning_master` 설정으로 고른다. 입력은 물체 위치(`base_link`), 재질, 과제 문장이다.

확인: 그리퍼를 닫은 뒤 위치가 완전히 닫힌 값(−0.010 m)보다 0.002 m 이상 크면 잡힌 것으로 본다. 팔을 든 뒤 같은 자리를 다시 관측해 물체가 사라졌는지로 한 번 더 확인한다.

### 4.6 place

놓기 가능 검사:
- 재활용함 앞 APPROACH 완료
- 들고 있음(그리퍼 위치 확인)
- 재활용함 재질과 들고 있는 물체 재질이 같음

실행: `ExecutePlace` action(실행기는 pick과 같은 방식으로 교체).

확인: 그리퍼가 열렸고 비었는지 본 뒤, 관측해서 물체가 재활용함 안에 있는지 확인한다.

## 5. 인터페이스 (`logicat_interfaces` 패키지)

초안을 [`logicat_interfaces/`](../logicat_interfaces)에 만들었다(2026-12-03, 빌드 확인). FAULT 코드는 `FaultCode.msg` 상수, 상태·작업·주행 모드 번호는 `MissionState.msg` 상수다.

| 종류 | 이름 | 내용 |
|---|---|---|
| msg | `HwState` | state(IDLE/RUN/FAULT), fault_reasons[], 배터리 전압 |
| msg | `MissionState` | state, task(kind, target_id), 찾은·넣은 개수, fault_code(7절), recoverable, `state_line`(7절 형식 문자열) |
| msg | `FloorObject`, `FloorObjectArray` | id, material, pose(`map`), height, confidence, status |
| msg | `RecycleBin` | material, pose, source |
| action | `Search` | goal: 스캔 각도 목록, 재활용함 검출 여부 / result: 물체·재활용함 목록 |
| action | `Detect` (PC) | goal: 없음 / result: 카메라 좌표 검출 목록 |
| action | `ExecutePick`, `ExecutePlace` (PC) | goal: 종류, 세움/누움, 위치(`base_link`), yaw, 잡을 높이, 그리퍼 Goal Current, 과제 문장 / feedback: 단계 / result: 성공, fault_code. VLA 계획의 D9(planning master 인터페이스) 제안 |
| srv | `/hw/start`, `/hw/stop`, `/hw/reset` | `std_srvs/Trigger` |
| topic | `/hw/state`, `/mission/state` | transient local |
| topic | `/mission/events` | 상태 전이 기록 |

## 6. 결정 사항과 남은 일

| 항목 | 상태 |
|---|---|
| 상위·하위 SM 구조, 모듈 구성 | 팀 화이트보드안과 같다(`state-machine-and-narration.md` 1절). 이 문서는 WAIT·DONE과 path_tracker 모드(NORMAL/APPROACH/RETREAT)를 더했다 |
| 집기·놓기 실행기 | 결정: 교체 가능한 action 인터페이스(SmolVLA / IK) |
| 물체 종류 이름 | can / bottle / carton / unknown(분류기·VLA 계획과 통일) |
| 재활용함 위치 | 결정: 설정 좌표와 탐색 둘 다 지원. 내려놓을 곳은 VLA 계획 D4로 팀 상의 중 |
| 전진 경로 플래너 | 임시 NavFn. Smac State Lattice(3 cm 차동 구동 동작 조각)로 교체 예정 |
| 손목 카메라 41° 불일치 | 미해결(VLA 계획 B3). 원인 범위는 joint4 영점 또는 브래킷 각도. 그동안 search는 바닥 평면 기준 우회를 쓴다(4.4절) |
| joint1 영점 | 결정(2026-12-03): 이 로봇은 모터 0° = 정면. 보정 없음(`joint_position_offsets` 0). 접힌 휴식 자세(joint1 틱 2020, −2.5°)에서 팔이 차체 앞뒤 방향인 것을 눈으로 확인했다. 팀원 측정(정면 = 모터 270°)은 다른 로봇이거나 재조립 전후 차이일 수 있어 확인 중이다. 로봇마다 다르면 보정값을 로봇별 설정으로 나눈다. 팀원의 관측 자세 joint1(모터 270°)은 이 로봇에서는 모터 0°(틱 2048)에 해당한다 |
| footprint | 주행 자세 기준 x −0.210 ~ +0.100, y ±0.158(2026-12-03, URDF 기준). D435 장착 후 줄자로 확인. 주행 중 관측 자세를 쓰면 그 자세로 다시 계산 |
| 탐색 지점 | 미정. 미로 지도에서 정함 |
| 목표 개수 | 3개(설정) |

## 7. 상태 줄과 FAULT 코드

팀원 초안의 상태 줄 형식과 코드 표를 그대로 쓰고, 이 설계에 필요한 코드만 더한다. `planning_master`가 `MissionState.state_line`에 상태 줄을 채우고, 상태 문장(VLM 또는 템플릿)은 이 줄만 읽는다.

```
State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1
State: FAULT | code: F21 | in: PICK | object: can
```

| 코드 | 의미 | 이 설계에서의 처리 |
|---|---|---|
| H01–H04 | 모터 무응답, 과부하·과열, 카메라 프레임 끊김, 배터리 | 상위 SM FAULT |
| **H05** (추가) | `/scan`·`/odom`·`/joint_states` 끊김, 컨트롤러 비활성 | 상위 SM FAULT |
| **H06** (추가) | `map → odom` 오래됨, PC–Pi 시각 차 0.2 s 초과 | 상위 SM FAULT |
| F10 | 한 번 스캔에 물체 없음 | 다음 탐색 지점. 지점 소진이면 DONE |
| F11 | 분류 불확실(unknown·partial) | 가까이 접근해 다시 관측, 2회 뒤 건너뜀 |
| **F12** (추가) | 카메라 자세를 못 구함(바닥 평면 맞춤 실패) | 그 각도 건너뜀, 스캔 전체가 실패하면 상위로 |
| F20 | 잡기 불가(닿지 않음·누움·크기 밖) | 접근 방향을 바꿔 PATH_PLANNING |
| F21 | 잡기 실패(빈손) | 3회 재시도(팀 초안), 이후 SEARCH |
| F22 | 운반 중 떨어뜨림 | 그 자리에서 SEARCH |
| F30 | 놓기 불가(재활용함 없음·가득 참) | 재활용함 탐색, 실패하면 FAULT |
| F31 | 놓기 실패(밖으로 떨어짐) | 떨어진 물체를 새 물체로 등록하고 SEARCH |
| F40 | 경로 없음 | 접근 방향 바꿔 3회, 이후 UNREACHABLE |
| F41 | 추종 실패·막힘 | 회전 빼내기 후 재계획 2회, 이후 FAULT |

## 8. 다음 계획

| 순서 | 작업 | 산출물 | 선행 조건 |
|---|---|---|---|
| 1 | ~~joint1 방향 확인~~ 완료(2026-12-03): 모터 0° = 정면, 보정 없음 유지 | – | – |
| 2 | **D9 인터페이스 합의**: `ExecutePick`/`ExecutePlace` 필드(5절)를 VLA 담당과 맞춤 | 합의된 action 정의 | 없음. VLA 계획 B0이 기다림 |
| 3 | `logicat_interfaces` 패키지(msg·action, FAULT 코드 상수) | 초안 완료(2026-12-03). 2의 합의 결과로 고침 | – |
| 4 | `hw_supervisor`: 감시 항목 8개, H코드, FAULT 동작 | mock bringup에서 각 항목을 끊어 FAULT·reset 시험 | 3 |
| 5 | `planning_master` 뼈대: FSM, task, 상태 줄, `/mission/events`, 모듈은 가짜 구현 | 가짜 모듈로 3개 수거 시나리오와 F코드별 전이 단위 시험 | 3 |
| 6 | path_planner·path_tracker 실물 연결(물체 없이 탐색 지점·재활용함 좌표만) | 미로에서 NORMAL·APPROACH·RETREAT, 막힘 감지 시험 | 5, footprint 줄자 확인 |
| 7 | Smac State Lattice 전환 | 3 cm 동작 조각 파일, loop7 지도에서 계획 시간 | 동작 조각 생성 |
| 8 | **41° 원인 시험**(VLA 계획 B3과 함께): joint4만 돌리며 바닥 평면 기울기·높이 기록 | 보정값 또는 URDF 수정 | 로봇, 회색 바닥 |
| 9 | search 연결: 바닥 평면 기준 카메라 자세, 검출 → `map` 등록 | 실물에서 물체 위치 오차(줄자 대비) | 5, 1 |
| 10 | pick·place 실행기 연결(SmolVLA shadow → 그리퍼만 → 전체) | VLA 계획 C1–E3과 같은 순서 | 2, 9 |
