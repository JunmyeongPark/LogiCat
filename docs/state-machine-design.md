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

- 코드는 `logicat_mission` 패키지다. 실행 파일 `mission_node` 하나가 노드 두 개(`hardware_state_machine`, `planning_master`)를 띄운다(`ros2 launch logicat_mission mission.launch.py`, mock 시험은 `mock:=true`). 폴더는 `state/`(상태 기계와 공통 타입), `planning/`(planning_master, target_planner, path_planner, path_tracker), `tasks/`(search, pick, place)로 나눈다. 하위 SM(`MissionStateMachine`)은 ROS 없는 순수 로직이라 `test/`에서 전이표를 시험한다.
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
| FAULT | 래치. Nav2·팔 목표를 모두 취소하고 `diff_drive_controller`를 비활성화해 바퀴를 세운다. 팔은 토크를 유지한다(물체를 든 채일 수 있어 접지 않는다). 원인이 사라져도 `/hw/reset` 전에는 나가지 않는다. 바퀴 컨트롤러가 내는 `/odom`은 FAULT 동안 끊기므로 FAULT·리셋 검사에서 빼고, 리셋 때 타이머를 새로 시작한다(빼지 않으면 리셋이 영원히 거부된다, 2026-12-03 mock 시험) |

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
    PATH_TRACKING --> PATH_PLANNING: 막힘·시간 초과(재계획) / 후진 끝, 다음 task
    PATH_TRACKING --> DONE: 후진 끝, 목표 개수 달성
    PICK --> PATH_TRACKING: 성공 → 후진(RETREAT), 이어서 BIN
    PICK --> SEARCH: 재시도 초과
    PLACE --> PATH_TRACKING: 성공 → 후진(RETREAT), 이어서 다음 물체·SEARCH·DONE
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

### 4.7 Nav2와 맞출 이름

path_planner·path_tracker·target_planner가 Nav2를 부를 때 쓰는 이름이다. 코드는 이 값을 `logicat_mission/config/mission.yaml`(`planning_master`의 `path_planner.*`, `path_tracker.*`, `target_planner.obstacles_topic`)에서 읽는다. Nav2 쪽 설정(`turtlebot3_manipulation_bringup/config/nav2.yaml`)은 `planning/path-planner` 브랜치에서 고치므로, 이름을 바꾸면 두 파일을 같이 바꾼다(2026-12-03 정함).

| 항목 | 이름·값 | Nav2 쪽 현재 상태 |
|---|---|---|
| 경로 계산 action | `/compute_path_to_pose`, `planner_id` = `GridBased` | 있음(NavFn). Smac State Lattice로 바꿔도 id `GridBased`는 유지 |
| 경로 footprint 검사 | planner_server 서비스 `/is_path_valid`(경로 전체를 비용 지도와 footprint로 검사) | 있음. footprint를 비워 보내면 비용 지도의 footprint를 쓰는지 확인 필요 |
| 추종 action | `/follow_path` | 있음 |
| NORMAL 모드 | controller `FollowPath`, goal checker `general_goal_checker`, progress checker `progress_checker` | 모두 있음(0.25 m / 0.25 rad, 20 s에 0.5 m) |
| APPROACH 모드 | controller `Approach`(MPPI 0.04 m/s), goal checker `precise_goal_checker`(0.02 m / 0.05 rad), progress checker `approach_progress_checker`(20 s에 0.05 m) | **없음.** `precise_goal_checker`는 주석 처리돼 있고 값도 0.25 m |
| APPROACH로 바꾸는 거리 | 남은 경로 0.30 m | – (코드가 정함) |
| 후진 action | `/backup`, 0.20 m, 0.05 m/s | 있음. 단 `backup.minimum_speed`가 0.10 m/s라 0.05 m/s를 요청해도 0.10 m/s로 올라간다. **0.05 이하로 낮춰야 함** |
| 막힘 감지 토픽 | 명령 `/cmd_vel_nav`, 실제 `/cmd_vel`, 2 s | 맞음. controller_server·behavior_server → `/cmd_vel_nav` → velocity_smoother → `/cmd_vel_smoothed` → collision_monitor → `/cmd_vel` → `diff_drive_controller` |
| 바닥 물체 장애물 | `/floor_objects/obstacles`(`sensor_msgs/PointCloud2`, `map`) | **없음.** global·local costmap obstacle layer의 관측원으로 추가(표시만, 지우기 없음) |
| 회전 빼내기(K6, P6) | `/spin`, 0.6 rad. 스캔에서 여유가 큰 쪽으로, 거절되면 반대쪽 | 있음(behavior_server `spin`) |
| 속도 명령 형식 | `geometry_msgs/TwistStamped`(`path_tracker.stuck.stamped`) | Lyrical 기본값 `enable_stamped_cmd_vel: true` |

PC 쪽 action 이름(Nav2 아님, 설정 `perception.detect_action`, `pick.action`, `place.action`): `/detect`, `/execute_pick`, `/execute_place`. 하드웨어 상태 기계의 FAULT 취소 목록에도 넣었다.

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
| **H07** (추가) | 비상 정지(`/estop`) | 상위 SM FAULT |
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
| **F90** (추가, D4) | 모듈 오류: 결과 없음·거부·남이 취소·형식 오류, 집기·놓기 시간 초과 | 재시도 없이 FAULT, 복구 횟수에 포함 |

## 8. 다음 계획

| 순서 | 작업 | 산출물 | 선행 조건 |
|---|---|---|---|
| 1 | ~~joint1 방향 확인~~ 완료(2026-12-03): 모터 0° = 정면, 보정 없음 유지 | – | – |
| 2 | **D9 인터페이스 합의**: `ExecutePick`/`ExecutePlace` 필드(5절)를 VLA 담당과 맞춤 | 합의된 action 정의 | 없음. VLA 계획 B0이 기다림 |
| 3 | `logicat_interfaces` 패키지(msg·action, FAULT 코드 상수) | 초안 완료(2026-12-03). 2의 합의 결과로 고침 | – |
| 4 | 하드웨어 상태 기계(`logicat_mission` `hardware_state_machine`) | 완료(2026-12-03). mock 시험 `test/hardware_mock_check.py` 15항목 통과(H1–H7, W3, G1). 실물 시험 남음 | – |
| 5 | 미션 상태 기계 전이 전부 + 단위 시험 | 완료(2026-12-03). 9.2.3의 모든 행 구현, D1–D8 제안대로. gtest 58개 통과(행마다 1개 이상 + 3개 수거 전체 시나리오) | – |
| 5a | planning_master 진입 동작·시간 제한, 모든 모듈(target_planner, path_planner, path_tracker, search, pick, place, 팔 동작, 복구) | 완료(2026-12-03). mock 미션 전체 시험 `test/mission_mock_world.py`(가짜 Nav2·인식·실행기, 실제 mock 팔·그리퍼): 정상, 빈손 재시도(C8), 막힘(K6) 세 경우 모두 물체 3개 DONE. 좌표 변환 gtest 4개(41° 틀린 TF에서도 위치가 맞음) | – |
| 6 | path_planner·path_tracker 실물 연결(물체 없이 탐색 지점·재활용함 좌표만) | 미로에서 NORMAL·APPROACH·RETREAT, 막힘 감지 시험 | 5, footprint 줄자 확인 |
| 7 | Smac State Lattice 전환 | 3 cm 동작 조각 파일, loop7 지도에서 계획 시간 | 동작 조각 생성 |
| 8 | **41° 원인 시험**(VLA 계획 B3과 함께): joint4만 돌리며 바닥 평면 기울기·높이 기록 | 보정값 또는 URDF 수정 | 로봇, 회색 바닥 |
| 9 | search 연결: 바닥 평면 기준 카메라 자세, 검출 → `map` 등록 | 실물에서 물체 위치 오차(줄자 대비) | 5, 1 |
| 10 | pick·place 실행기 연결(SmolVLA shadow → 그리퍼만 → 전체) | VLA 계획 C1–E3과 같은 순서 | 2, 9 |

작업 브랜치(2026-12-03 정함). 고치는 파일이 겹치지 않게 나눈다.

| 브랜치 | 맡는 일 | 고치는 파일 |
|---|---|---|
| `planning/path-planner` | Nav2 주행: 4.7절의 "없음" 항목(APPROACH 모드, `backup.minimum_speed`, 바닥 물체 관측원), 7번 Smac State Lattice, footprint 줄자 확인. 상태 기계 없이 RViz·`ros2 action send_goal`로 시험 | `turtlebot3_manipulation_bringup/config/nav2.yaml`, navigation launch, 주행 시험 도구 |
| `planning/state-machine` | 상태 기계와 모듈: `PlanningMaster::enter()`와 상태별 시간 제한, path_planner·path_tracker·target_planner, 하드웨어 상태 기계 실물 시험, 이후 search·pick·place | `logicat_mission/`, `logicat_interfaces/`, 이 문서 |

- 6번(실물 연결)은 path-planner의 APPROACH 모드가 실물에서 된 뒤 `planning/state-machine`에 `planning/path-planner`를 병합해서 한다.
- main PR은 path-planner(주행 개선)를 먼저 올린다.

## 9. 전이표 (구현 기준)

이 절이 `planning_master`와 `hw_supervisor` 전이 코드의 기준이다. 3절 그림은 요약이고, 둘이 다르면 이 절을 따른다. 행 ID(G1, S1 …)는 단위 시험 이름으로 쓴다.

### 9.1 하위 SM이 들고 다니는 값 (context)

| 값 | 내용 |
|---|---|
| `task` | kind(SEARCH_VIEWPOINT/OBJECT/BIN/RETREAT), target_id, goal_pose, `attempt`(접근 방향 변형 번호) |
| `after_retreat` | RETREAT가 끝난 뒤 할 일: BIN / NEXT(다음 물체 또는 SEARCH) / DONE |
| `holding` | 물체를 들고 있는지, 든 물체 id |
| `reobserve` | OBJECT task가 "가까이 가서 다시 보기"인지(F11) |
| `viewpoint_index` | 다음 탐색 지점 번호 |
| 시도 횟수 | 물체별 `grasp_attempts`·`reobserve_count`·미세 접근 횟수, task별 `replans`, 미션 전체 `fault_count` |
| `unstick` | 다음 PATH_PLANNING 진입 때 먼저 회전 빼내기를 할지(K6, P6) |
| 요청 번호 | 지금 상태가 보낸 마지막 요청의 번호(9.2.2 규칙 1) |
| 개수 | `objects_placed`, `objects_goal` |
| `fault` | 마지막 FaultCode, recoverable |

WAIT로 갈 때(상위 SM이 RUN을 벗어남) context를 지우지 않는다. RUN으로 돌아오면 이어서 한다. `/mission/reset`만 context를 지운다.

`attempt`와 `replans`는 **task가 바뀔 때만** 0으로 되돌린다. 같은 task 안에서 재계획(K6 → PATH_PLANNING → P1)할 때 되돌리면 막힘과 재계획이 끝없이 반복된다.

### 9.2 하위 SM 전이

상태 기계는 **이벤트**에만 반응한다. 한 행은 "이벤트 하나 + 가드"로 정해지고, 같은 이벤트라도 가드가 다르면 행을 나눈다. 정책 결정이 필요한 곳은 행에 [D번호]를 달고 9.7절에 모았다.

#### 9.2.1 이벤트 목록

| 이벤트 | 내는 곳 | 언제 | 내용(payload) |
|---|---|---|---|
| `hw.run` | `/hw/state` 구독 | 상위 SM이 RUN이 됨(바뀌는 순간 1회) | – |
| `hw.not_run` | `/hw/state` 구독 | 상위 SM이 RUN에서 IDLE·FAULT로 바뀜 | 상위 상태, faults |
| `mission.reset` | `/mission/reset` 서비스 | 요청 수신 | – |
| `search.result` | search 모듈 | 스캔이 끝남(팔 이동 → 각도별 `Detect` → `map` 등록) | 물체·재활용함 목록, fault(""/F10/F11/F12) |
| `plan.result` | path_planner | 경로 계산이 끝남(`ComputePathToPose` + 경로 위 footprint 검사) | 경로 유무, Nav2 오류 코드, footprint 검사 결과 |
| `track.result` | path_tracker | 추종 action이 끝남 | ARRIVED / NAV2_FAILED(Nav2 오류 코드) / BACKUP_FAILED |
| `track.stuck` | path_tracker 감시 | 추종 중 MPPI 출력(`/cmd_vel_nav`) ≠ 0인데 `/cmd_vel` ≈ 0이 `track.stuck_time` 이상 | – |
| `pick.result` | pick 모듈 | 검사에서 멈췄거나 `ExecutePick` 결과 수신 | stage(CHECK/EXECUTE), success, fault, 검사 실패 이유(NOT_IN_REACH/NOT_FOUND/CLASS_UNKNOWN/CANNOT_GRASP) |
| `place.result` | place 모듈 | 검사에서 멈췄거나 `ExecutePlace` 결과 수신 | stage, success, fault, 검사 실패 이유(BIN_NOT_SEEN/CLASS_MISMATCH) |
| `recovery.result` | FAULT 복구 동작 | 팔 자세 이동이 끝남 | ok / failed |
| `grip.lost` | 그리퍼 감시 | `holding`인데 그리퍼 위치가 닫힌 값(−0.010 m) + `grip.empty_margin` 이하 | – |
| `<모듈>.timeout` | planning_master 타이머 | 요청을 보낸 뒤 그 상태의 제한 시간이 지남. 낸 뒤 요청을 취소한다 | – |
| `<모듈>.error` | 결과 해석(9.2.2) | 결과가 없거나 앞뒤가 안 맞음: 서버 없음, 요청 거부, 외부에서 취소·중단, 형식 오류 | 이유 |

`<모듈>`은 search, plan, track, pick, place, recovery다.

#### 9.2.2 결과 해석 규칙

1. **요청 번호:** 요청마다 번호를 붙인다. 지금 상태가 보낸 마지막 요청이 아닌 결과(이미 지나간 요청)는 버린다.
2. **자기 취소는 이벤트가 아니다:** planning_master가 스스로 취소한 요청(G1, G3, timeout)의 결과는 버린다. 취소의 원인 이벤트(`hw.not_run` 등)로 이미 전이했기 때문이다.
3. **남이 끊은 요청은 `<모듈>.error`:** 서버가 2 s 안에 응답하지 않음, 요청 거부, planning_master가 취소하지 않았는데 취소·중단됨.
4. **success와 fault가 어긋난 결과:** `success=true`인데 fault가 있으면 success를 따르고 경고를 남긴다[D5]. `success=false`인데 fault가 비었으면 `<모듈>.error`[D4].
5. **H 코드가 결과에 오면** 항상 FAULT로 가고, FAULT에서 복구하지 않는다(R2). 상위 SM도 같은 고장을 따로 감지할 수 있다.
6. **timeout 기준:** 요청을 보낸 시각부터 잰다. 상태 안에서 요청을 다시 보내면(C7 등) 다시 잰다.

#### 9.2.3 상태별 전이

"동작"은 전이할 때 한 번 한다. 상태에 들어갈 때 하는 일(진입 동작)은 상태 이름 옆에 적었다. 공통 규칙: task를 BIN으로 정할 때 그 종류의 재활용함 위치를 모르면 대신 SEARCH(`detect_bins`)로 간다.

**전체** (G1·G2는 WAIT·DONE 제외, G3은 모든 상태)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| G1 | `hw.not_run` | – | 진행 중 요청 모두 취소, 차체 정지. 팔은 그대로(토크 유지) | WAIT |
| G2 | `grip.lost` | 상태가 PATH_PLANNING·PATH_TRACKING | `holding` 해제, 그 물체를 DETECTED(위치 모름)로, 로봇 앞 0.10 m 중심 0.30 m 원의 탐색 영역을 "안 봄"으로 되돌림(관측 무효화), fault F22 | FAULT |
| G3 | `mission.reset` | – | 진행 중 요청 모두 취소, context 지움 | WAIT |

**WAIT** (진입: 없음)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| W1 | `hw.run` | `objects_placed ≥ objects_goal` | – | DONE |
| W2 | `hw.run` | 그리퍼에 물체가 있음(실측)[D7] | `holding` 확정, task = BIN | PATH_PLANNING |
| W3 | `hw.run` | 그 밖 | `holding` 해제 | SEARCH |

**SEARCH** (진입: search 모듈 요청. 재활용함 위치가 필요하고 모르면 `detect_bins`)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| S1 | `search.result` | (fault "" ∨ (fault F10 ∧ 경로 단계 아님)) ∧ 안 들고 있음 ∧ 집을 물체 있음(CONFIRMED, unknown 아님, UNREACHABLE 아님; 이번 스캔에서 못 봤어도 기록된 물체 포함) | target_planner가 고름, task = OBJECT | PATH_PLANNING |
| S2 | `search.result` | (fault "" ∨ F10) ∧ `holding` ∧ 그 종류 재활용함을 앎 | task = BIN | PATH_PLANNING |
| S3 | `search.result` | fault F11 ∧ 그 물체 `reobserve_count < search.max_reobserve` | task = OBJECT + `reobserve`, `reobserve_count`++ | PATH_PLANNING |
| S4 | `search.result` | fault F11 ∧ 다시 보기 소진 | 그 물체를 UNREACHABLE(분류 불가)로, 이어서 S5·S6 판단 | S5·S6 |
| S5 | `search.result` | ((fault F10 ∧ S1·S2·S13에 해당 안 함) ∨ (fault "" ∧ 쓸 목표 없음)) ∧ 탐색 지점 남음 | `viewpoint_index`++, task = SEARCH_VIEWPOINT | PATH_PLANNING |
| S6 | `search.result` | ((fault F10 ∧ S1·S2·S13에 해당 안 함) ∨ (fault "" ∧ 쓸 목표 없음)) ∧ 탐색 지점 없음 | 결과 보고 | DONE |
| S7 | `search.result` | fault F12 | fault F12 | FAULT |
| S8 | `search.timeout` | – | 요청 취소, fault F12(detail: timeout) | FAULT |
| S9 | `search.error` | – | fault F90[D4] | FAULT |
| S10 | `search.result` | fault가 H 코드(H03 카메라 끊김) | 코드 그대로(9.2.2 규칙 5, 복구 안 함) | FAULT |

> F10(이번 스캔에서 아무것도 못 봄)이어도 이미 아는 것으로 할 일이 남을 수 있습니다(2026-12-04). 함 앞에서 태그만 보는 스캔(TagOnly)은 원래 물체를 찾지 않습니다. 그래서 다음 순서로 봅니다. 들고 있으면 함을 알 때 S2, 경로 단계에서 모르면 S13입니다. 빈손이면 경로 단계가 아닐 때 기록된 물체로 S1입니다. 그 밖에는 S5·S6입니다. 경로 단계의 빈손은 전과 같이 기록하고 지나갑니다(S5). 이 규칙이 없을 때는 함 앞에서 물체를 든 채 E2로 시작점에 돌아가 0개로 끝났습니다(docs/sm-scenario-random.md 발견 1).

**PATH_PLANNING** (진입: 회전 원(0.333 m) 안에 기록된 바닥 물체가 있으면 먼저 직진으로 비킴: 앞이 비었으면 전진, 아니면 후진(실패해도 계속). 들고 있고 앞이 막혔으면 대신 `plan.result`(put_down)로 X4를 요청([mission-flow.md](mission-flow.md) "회전 여유", 2026-12-04). 그다음 `unstick` 표시가 있으면 돌 수 있는 방향으로 회전 빼내기(실패해도 계속), 그다음 경로 요청. OBJECT·BIN은 `attempt`번째 접근 방향(0°, +30°, −30°, +60°, −60°). RETREAT는 이 상태를 거치지 않는다)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| P1 | `plan.result` | 경로 있음 ∧ footprint 검사 통과 | `unstick` 표시 지움 | PATH_TRACKING |
| P2 | `plan.result` | 실패(경로 없음 ∨ footprint 실패) ∧ Nav2 코드 ≠ START_OCCUPIED ∧ task ∈ {OBJECT, BIN} ∧ `attempt + 1 < plan.max_attempts` | `attempt`++ | PATH_PLANNING(다시) |
| P3 | `plan.result` | 실패 ∧ task OBJECT ∧ 소진 | 물체를 UNREACHABLE로. 다른 집을 물체가 있으면 task = OBJECT | PATH_PLANNING / 없으면 SEARCH |
| P4 | `plan.result` | 실패 ∧ task SEARCH_VIEWPOINT | 그 지점 건너뜀, `viewpoint_index`++ | PATH_PLANNING / 지점 없으면 DONE |
| P5 | `plan.result` | 실패 ∧ task BIN ∧ 소진 | fault F40 | FAULT |
| P6 | `plan.result` | Nav2 코드 = START_OCCUPIED(로봇이 장애물 칸 위) ∧ 처음[D3] | `unstick` 표시 | PATH_PLANNING(다시) |
| P7 | `plan.timeout` | – | 요청 취소, `plan.result` 실패와 같게 P2–P5로[D1] | P2–P5 |
| P8 | `plan.error` | – | fault F90 | FAULT |
| X4 | `plan.result` put_down | 들고 있음 ∧ 들고 있는 물체를 회전 때문에 내려놓은 적 없음 | `turn_drops`에 기록, `dropping`(바꿔 들기 대상 없음) | PLACE(후진 → 돌아서 바닥에 내려놓기). X5: 성공하면 후진 뒤 K5([mission-flow.md](mission-flow.md)) |

**PATH_TRACKING** (진입: OBJECT·BIN은 남은 거리 `approach.distance`까지 NORMAL, 그 뒤 APPROACH. SEARCH_VIEWPOINT는 NORMAL. RETREAT는 Nav2 `BackUp`으로 `retreat.distance`)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| K1 | `track.result` | ARRIVED ∧ task OBJECT ∧ `reobserve` | – | SEARCH(제자리, 좁은 각도) |
| K2 | `track.result` | ARRIVED ∧ task OBJECT | – | PICK |
| K3 | `track.result` | ARRIVED ∧ task BIN | – | PLACE |
| K4 | `track.result` | ARRIVED ∧ task SEARCH_VIEWPOINT | – | SEARCH |
| K5 | `track.result` | ARRIVED ∧ task RETREAT | `after_retreat`가 NEXT면 L3과 같게 다음 일 / BLOCKER면 X3. 2026-12-09(main #17)부터 RETREAT는 X2·X5 내려놓기 뒤에만 있다(C7·L3·L4는 후퇴 없이 바로 다음 일) | PATH_PLANNING / SEARCH |
| K6 | `track.stuck` | task ≠ RETREAT ∧ `replans < track.max_replans` | 추종 취소, `unstick` 표시, `replans`++ | PATH_PLANNING |
| K7 | `track.result` | NAV2_FAILED ∧ task ≠ RETREAT ∧ `replans < track.max_replans` | `replans`++ | PATH_PLANNING |
| K8 | `track.timeout` | task ≠ RETREAT ∧ `replans < track.max_replans` | 추종 취소, `replans`++[D2] | PATH_PLANNING |
| K9 | `track.stuck` / `track.result` NAV2_FAILED / `track.timeout` | task ≠ RETREAT ∧ `replans` 소진 | (timeout이면 추종 취소) fault F41 | FAULT |
| K10 | `track.result` BACKUP_FAILED / `track.timeout` | task RETREAT | 후퇴를 건너뛰고 기록, 이어서 K5와 같게 | K5와 같음 |
| K11 | `track.error` | – | fault F90 | FAULT |

**PICK** (진입: pick 모듈 요청: 차체 정지 대기 → 다시 관측 → 집기 가능 검사 → 통과하면 `ExecutePick`)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| C1 | `pick.result` | CHECK ∧ NOT_IN_REACH ∧ 미세 접근 < `pick.max_fine_approach` | 새 관측으로 접근 자세 다시 계산, task = OBJECT(같은 물체), 미세 접근++ | PATH_PLANNING |
| C2 | `pick.result` | CHECK ∧ NOT_IN_REACH ∧ 미세 접근 소진 | F20으로 보고 C4·C5와 같게 | C4·C5 |
| C3 | `pick.result` | CHECK ∧ NOT_FOUND | 물체를 DETECTED(옮겨짐)로, 기록 위치 중심 0.25 m 원의 탐색 영역을 "안 봄"으로 되돌림 | SEARCH(제자리) |
| C4 | `pick.result` | CHECK ∧ CANNOT_GRASP(F20) ∧ `attempt + 1 < plan.max_attempts` | `attempt`++(다른 방향에서 접근) | PATH_PLANNING |
| C5 | `pick.result` | CHECK ∧ F20 ∧ 소진 | 물체를 UNREACHABLE로, 이어서 P3과 같게 | PATH_PLANNING / SEARCH |
| C6 | `pick.result` | CHECK ∧ CLASS_UNKNOWN | S3·S4와 같게 | PATH_PLANNING / S5·S6 |
| C7 | `pick.result` | EXECUTE ∧ success | `holding`, 물체 PICKED, 팔을 운반 자세로. 후퇴 없음(2026-12-09, main #17: 제자리에서 돌고, 돌 자리가 모자라면 PATH_PLANNING 진입에서 비킴). 함 재질을 알면 task = BIN / 모르면, 경로 단계이거나 정지 스캔을 끈 때(`search.scan_at_stops` false) 함 앞 지점(S13과 같은 규칙, 못 가면 S14·S16·S17) / 그 밖은 함 찾기(`search_bins`) | PATH_PLANNING / SEARCH |
| C8 | `pick.result` | EXECUTE ∧ F21 ∧ `grasp_attempts < pick.max_attempts` | `grasp_attempts`++, 다시 요청 | PICK(다시) |
| C9 | `pick.result` | EXECUTE ∧ F21 ∧ 소진 | 물체를 UNREACHABLE(집기 실패)로, 팔을 주행 자세로 | SEARCH(제자리) |
| C10 | `pick.result` | fault가 H 코드 | – | FAULT |
| C11 | `pick.timeout` | – | 요청(실행기 포함) 취소, fault F90(detail: timeout)[D6] | FAULT |
| C12 | `pick.error` | – | fault F90 | FAULT |
| C13 | `pick.result` | CHECK ∧ NO_VIEW(다시 관측에 바닥 평면·TF 없음) | fault F12. 물체는 확인하지 못했을 뿐 옮겨진 근거가 없으므로 위치를 그대로 둠(2026-12-04, 전에는 C3) | FAULT |

**PLACE** (진입: place 모듈 요청: 놓기 가능 검사 → 통과하면 `ExecutePlace`)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| L1 | `place.result` | CHECK ∧ (BIN_NOT_SEEN ∨ CLASS_MISMATCH) ∧ 재활용함 출처가 검출 | 그 재활용함 삭제, `detect_bins` | SEARCH |
| L2 | `place.result` | CHECK ∧ (BIN_NOT_SEEN ∨ CLASS_MISMATCH) ∧ 출처가 설정 ∧ L10 안 됨(재질이 태그에서 온 것이 아님, 또는 다시 보기를 이미 씀) | fault F30(설정 좌표가 틀림) | FAULT |
| L10 | `place.result` | L2 조건 ∧ 재질이 태그에서 옴 ∧ 다시 보기 남음(`limits.bin_view_retries` 1) | 그 함의 재질을 잊고 함 앞(`bin_check_distance` + `bin_check_retry_extra` 0.10 m)에서 넓게 스캔(F30 정책 (b), 2026-12-07) | PATH_PLANNING |
| L3 | `place.result` | EXECUTE ∧ success ∧ `objects_placed + 1 < objects_goal` | `holding` 해제, 물체 PLACED, `objects_placed`++. 후퇴 없이(2026-12-09, main #17) 바로 다음 일: 정지 스캔을 하면 경로 단계가 아니고 집을 물체가 있을 때 task = OBJECT / 아니면 제자리 SEARCH. 정지 스캔을 끄면(`search.scan_at_stops` false, 실물 기본) 기록으로 정한다: 집을 물체가 있으면 task = OBJECT(행은 L3 그대로), 불명확 물체가 있으면 S3, 그 밖은 S5·S6 등 그 행 | PATH_PLANNING / SEARCH |
| L4 | `place.result` | EXECUTE ∧ success ∧ `objects_placed + 1 ≥ objects_goal` | L3과 같이 놓은 것을 센다. 후퇴 없음. 시작 자세를 알면 task = HOME, phase RETURN(행은 K12) / 모르면 끝 | PATH_PLANNING(K12) / DONE |
| L5 | `place.result` | EXECUTE ∧ F31 | `holding` 해제, 떨어진 물체를 새 물체(DETECTED)로, 함 중심(로봇 앞 `bin_distance`) 0.30 m 원의 탐색 영역을 "안 봄"으로. 바닥 내려놓기(X1·X4) 중이면 로봇 앞 `place.floor_x` 중심 0.25 m 원 | SEARCH(제자리) |
| L6 | `place.result` | EXECUTE ∧ F22 | `holding` 해제, 물체를 DETECTED로, 탐색 영역은 L5와 같게 되돌림, fault F22 | FAULT |
| L7 | `place.result` | fault가 H 코드 | – | FAULT |
| L8 | `place.timeout` | – | 요청 취소, fault F90(detail: timeout)[D6] | FAULT |
| L9 | `place.error` | – | fault F90 | FAULT |
| L11 | `place.result` | EXECUTE ∧ F30(실행기가 이 자리에서 못 넣음) ∧ 함 task ∧ 들고 있는 물체당 1번(`limits.place_retries`) | 다음 접근 방향(`attempt`++)으로 다시 감(F30 정책 (b), 2026-12-07) | PATH_PLANNING |
| L12 | `place.result` | EXECUTE ∧ F30 ∧ L11을 이미 씀 | fault F30, 복구 없음(R2) | FAULT |

**FAULT** (진입: 진행 중 요청 모두 취소, 차체 정지, `fault_count`++, 상태 줄 기록, 복구 요청: 들고 있으면 팔을 운반 자세로, 아니면 주행 자세로)

| ID | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|
| R1 | `recovery.result` | ok ∧ F 코드(F30 제외) ∧ `fault_count ≤ fault.max_per_mission` | 접근 방향 시도(`attempt`)를 0으로 되돌림. P5로 다 쓴 task를 그대로 다시 계획하면 마지막 방향만 되풀이해 바로 실패하기 때문(2026-12-04) | `holding`이면 task = BIN → PATH_PLANNING, 아니면 SEARCH(제자리). 정지 스캔을 끈 실물 기본(`search.scan_at_stops: false`)에서는 기록으로 다음 일을 정하되, F22(G2·L6 떨어뜨림)였으면 떨어진 자리를 보도록 SEARCH(2026-12-04) |
| R2 | `recovery.result` | ok ∧ (H 코드 ∨ F30 ∨ 횟수 초과) | `recoverable` = false 발행 → 상위 SM이 FAULT로 가고 G1로 WAIT | FAULT 유지 |
| R3 | `recovery.result` | failed | 같음 | FAULT 유지 |
| R4 | `recovery.timeout` / `recovery.error` | – | 같음 | FAULT 유지 |

**DONE** (진입: 팔을 주행 자세로, 결과 보고). `hw.not_run`·`hw.run`에는 반응하지 않는다[D8]. 다음 미션은 G3(`mission.reset`).

### 9.3 상위 SM 전이

| ID | 상태 | 이벤트 | 가드 | 동작 | 다음 |
|---|---|---|---|---|---|
| H1 | IDLE | `/hw/start` | 감시 항목 모두 정상 | – | RUN |
| H2 | IDLE | `/hw/start` | 하나라도 비정상 | 거부, 응답에 이유 | IDLE |
| H3 | RUN | `/hw/stop` | – | – (하위 SM은 G1) | IDLE |
| H4 | IDLE·RUN | 감시 항목 위반(H01–H06) | – | FAULT 진입 동작 | FAULT |
| H5 | RUN | 하위 SM `recoverable` = false | – | FAULT 진입 동작, 하위 SM의 코드를 그대로 기록 | FAULT |
| H6 | FAULT | `/hw/reset` | 감시 항목 모두 정상 | `diff_drive_controller` 다시 활성화 | IDLE |
| H7 | FAULT | `/hw/reset` | 비정상 남음 | 거부, 응답에 이유 | FAULT |

FAULT 진입 동작: Nav2 목표 취소, `diff_drive_controller` 비활성화(바퀴 정지), 팔 토크 유지, `HwState.faults` 발행. 감시 항목이 정상으로 돌아와도 스스로 나가지 않는다(래치).

기록(2026-12-09): 모든 행을 `/mission/events`에 남기고 이유는 행 ID로 시작한다(`H1: /hw/start`). 거부 H2·H7도 이벤트로 남기며 `from = to`다. 처음부터 한 번도 못 받은 항목(준비 안 됨)은 고장이 아니라 `HwState.warnings`에 `not ready: <항목>`으로 낸다. 행이 없는 하위 SM 동작은 `act/<종류>: <설명>` 이벤트(`from = to`)로 남긴다. 인터페이스(`logicat_interfaces`)는 바꾸지 않았다.

### 9.4 파라미터 (초기값)

| 이름 | 값 | 근거 |
|---|---|---|
| `objects_goal` | 3 | 미션 |
| `search.joint1_angles` | −60, −30, 0, 30, 60° | |
| `search.settle` / `search.detect_timeout` / `search.timeout` | 0.5 s / 5 s / 60 s | 검출 0.28 s + 분류 0.82 s(팀 실험) |
| `search.max_reobserve` | 2 | |
| `plan.max_attempts` / `plan.timeout` | 3 / 2 s | 접근 방향 0°, ±30°부터 |
| `approach.distance` / `approach.tolerance` | 0.30 m / 0.02 m, 0.05 rad | 손 닿는 범위가 7 cm 폭 |
| `track.max_replans` / `track.stuck_time` | 2 / 2 s | 12-02 loop7 교착 패턴 |
| `track.timeout` | max(30 s, 3 × 경로 길이 / 0.08 m/s) | |
| `retreat.distance` / `retreat.speed` | 0.20 m / 0.05 m/s | 후방 ±19° 사각 |
| `pick.reach_x` / `pick.reach_y` | 0.13–0.20 m / ±0.05 m (`base_link`) | joint1 축에서 0.22–0.29 m(시뮬) |
| `pick.still` | 0.005 m/s, 0.01 rad/s, 0.5 s 이상 | |
| `pick.max_attempts` / `pick.max_fine_approach` / `pick.timeout` | 3 / 2 / 45 s | F21 3회(팀 초안). 제한 시간은 정지 대기·다시 관측·실행기·운반 자세까지(구현 `timeouts.pick`) |
| `place.timeout` | 40 s | 실행기와 주행 자세 복귀까지(`timeouts.place`) |
| `plan.timeout`(회전 빼내기 포함) / `recovery.timeout` | 25 s / 20 s | Spin 두 번 + 경로 요청(`timeouts.unstick`), 팔 자세 복구(`timeouts.recovery`) |
| `grip.empty_margin` | 0.002 m | 닫힌 값 −0.010 m 대비 |
| `fault.max_per_mission` | 3 | |

### 9.5 상태 줄

팀 초안 형식(`State`가 먼저, `키: 값`을 `|`로 연결)을 따른다.

| 상태 | 예 |
|---|---|
| WAIT | `State: WAIT \| hw: IDLE \| placed: 1/3` |
| SEARCH | `State: SEARCH \| step: 3/5 \| viewpoint: 2/4 \| found: can, carton` |
| PATH_PLANNING | `State: PATH_PLANNING \| task: object \| object: can \| attempt: 2` |
| PATH_TRACKING | `State: PATH_TRACKING \| task: bin \| bin: plastic \| mode: approach \| remaining: 0.25 m` |
| PICK | `State: PICK \| object: can \| target: 0.16 m, left 3 deg \| attempt: 1` |
| PLACE | `State: PLACE \| object: bottle \| bin: plastic` |
| FAULT | `State: FAULT \| code: F21 \| in: PICK \| object: can` |
| DONE | `State: DONE \| placed: 3/3` |

### 9.6 전이표를 만들며 드러난 미정 사항

| 항목 | 문제 | 제안 |
|---|---|---|
| 운반 자세 | 물체를 든 채 주행할 팔 자세가 없다. 이 자세가 footprint를 넘으면 경로 계획과 충돌 감시가 틀린다 | 운반 자세를 정하고 그 자세의 footprint를 따로 둔다(Nav2 footprint를 task에 따라 바꿈). **D16 결정(2026-12-07, 사용자):** 빈손 주행 자세 = 관측 자세 `[0, −0.446, −1.072, 1.985]`, 팔·카메라 외곽(x −0.197~+0.077, y ±0.153)이 Nav2 footprint `x −0.210~+0.100, y ±0.158` 안이라 footprint는 그대로 둔다. 운반 자세 `[0, −1.0, 0.7, 0.3]`에서 쥔 물체 앞 끝은 실물에서 재고, +0.100 m를 넘으면 운반 자세를 당기거나 footprint 앞을 늘린다 |
| 들고 재활용함 찾기 | 든 물체가 손목 카메라를 가릴 수 있어 S2(들고 SEARCH)가 안 될 수 있다 | 재활용함은 설정 좌표를 기본으로. 탐색은 들기 전에 미리 해 둔다 |
| 상위 FAULT 중 든 물체 | 토크를 유지하지만 배터리 방전이면 결국 놓친다 | 사람이 꺼내는 절차를 운영 문서에 둔다 |
| 집기 실패 물체 | C8에서 UNREACHABLE로 두면 그 물체는 끝까지 안 집는다 | 다른 물체를 다 처리한 뒤 한 번 더 시도할지 정한다 |
| 후퇴 사각 | LiDAR가 후방 ±19°를 못 본다 | `BackUp` 충돌 검사(비용 지도 기억)만 믿는다. 0.20 m, 0.05 m/s로 제한 |

### 9.7 정책 결정이 필요한 항목

9.2절에서 [D번호]로 표시한 곳이다. **2026-12-03: 모두 제안대로 적용해 구현했다**(`logicat_mission` `mission_state_machine`). 바꾸면 해당 행만 고친다.

| 번호 | 질문 | 제안 | 이유 |
|---|---|---|---|
| D1 | 경로 계산 시간 초과(`plan.timeout`)를 경로 없음(F40)과 똑같이 볼까? | 예. 접근 방향을 바꿔 다시 계산 | Pi에서 계산이 길어지는 것도 목표가 어렵다는 뜻 |
| D2 | 추종 시간 초과(`track.timeout`)를 막힘(F41)과 똑같이 재계획할까? | 예 | 둘 다 "가고 있는데 못 감" |
| D3 | 로봇이 장애물 칸 위에 있다(START_OCCUPIED)고 나오면? | 접근 방향을 바꾸지 않고, 빼내기 1회 후 다시 계산. 두 번째면 P2–P5 | 접근 방향을 바꿔도 출발점 문제는 안 풀림 |
| D4 | 결과가 없음·거부·남이 취소·`success=false`인데 fault 없음은? | 새 코드 **F90(모듈 오류)** 으로 바로 FAULT(재시도 없음). `FaultCode.msg`에 추가 | 실행기·서버 버그나 통신 문제라 같은 요청을 다시 해도 같을 가능성이 큼. 복구 횟수에는 포함 |
| D5 | `success=true`인데 fault가 있으면? | success를 따르고 경고 기록 | 동작은 됐으니 미션은 진행 |
| D6 | 집기·놓기 시간 초과는 어떤 코드? | F90(detail: timeout) | 빈손(F21)인지 아닌지 모름. 복구 단계에서 그리퍼로 확인 |
| D7 | 중단(WAIT) 뒤 다시 RUN이 되면 "들고 있음"은 무엇을 믿을까? | 그리퍼 실측을 믿음(context보다 우선) | 중단 중 사람이 물체를 꺼냈을 수 있음 |
| D8 | DONE에서 상위 SM이 멈췄다 다시 켜지면? | DONE 유지. 새 미션은 `/mission/reset` | 끝난 미션이 저절로 다시 시작하면 안 됨 |

## 10. 동작 흐름 한눈에 보기

9절 전이표를 그림과 표로 요약했다. 화살표의 글자(W3, S1, K5 …)는 9절의 행 ID이고, 자세한 가드는 9절에 있다. 3절 그림보다 이 절과 9절이 최신이다(2026-12-03 구현 기준).

### 10.1 두 상태 기계의 관계

- **하위 SM은 상위 SM이 RUN일 때만 움직인다.** RUN을 벗어나면 하던 요청을 모두 취소하고 WAIT에서 기다린다(G1). 이때 context는 지우지 않는다.
- **하위 SM이 스스로 복구하지 못하면** `recoverable = false`를 내고(R2–R4), 상위 SM이 FAULT로 바퀴를 세운다(H5).
- **다시 움직이려면 사람이** 원인을 없애고 `/hw/reset` → `/hw/start`를 보낸다.

```mermaid
flowchart LR
    OP(["운영자"])
    subgraph HW["상위 SM · hardware_state_machine"]
        direction TB
        H_IDLE["IDLE"] -->|"H1 /hw/start, 점검 통과"| H_RUN["RUN"]
        H_RUN -->|"H3 /hw/stop"| H_IDLE
        H_RUN -->|"H4 감시 위반·비상 정지<br/>H5 미션 복구 불가"| H_FAULT["FAULT (래치)"]
        H_IDLE -->|"H4"| H_FAULT
        H_FAULT -->|"H6 /hw/reset, 원인 해소"| H_IDLE
    end
    subgraph MS["하위 SM · planning_master"]
        M["WAIT → SEARCH → … → DONE"]
    end
    OP -->|"/hw/start · /hw/stop · /hw/reset"| HW
    OP -->|"/mission/reset (G3)"| MS
    H_RUN -.->|"RUN 진입: hw.run (W1–W3)<br/>RUN 이탈: hw.not_run (G1 → WAIT)"| M
    M -.->|"recoverable = false (R2–R4)"| H_RUN
```

### 10.2 정상 흐름

같은 상태(PATH_PLANNING, PATH_TRACKING)가 task에 따라 여러 번 나와서 상자를 나눠 그렸다. 2026-12-09(main #17)부터 집기·놓기 뒤 후진은 없다. 제자리에서 돌고, 돌 자리가 모자라면 PATH_PLANNING 진입에서 비킨다. 후진(RETREAT, Nav2 `BackUp`)은 X2·X5 내려놓기 뒤에만 남았다.

```mermaid
flowchart TD
    W(["WAIT"]) -->|"W3 hw.run"| S["SEARCH<br/>팔 회전 스캔, 물체 등록"]
    S -->|"S1 집을 물체 있음<br/>task = OBJECT"| PO["PATH_PLANNING<br/>물체 앞 접근 자세로 경로"]
    PO -->|"P1"| TO["PATH_TRACKING<br/>NORMAL → APPROACH"]
    TO -->|"K2 도착"| C["PICK<br/>검사 → ExecutePick"]
    C -->|"C7 잡음, 후퇴 없음<br/>task = BIN"| PB["PATH_PLANNING<br/>재활용함 앞 경로"]
    PB -->|"P1"| TBIN["PATH_TRACKING<br/>NORMAL → APPROACH"]
    TBIN -->|"K3 도착"| L["PLACE<br/>검사 → ExecutePlace"]
    L -->|"L3 넣음, 찾아 둔 물체 있음<br/>task = OBJECT"| PO
    L -->|"L3 넣음, 집을 물체 없음"| S
    L -->|"L4 목표 개수 달성, 시작 자세를 앎<br/>K12 task = HOME"| PH["PATH_PLANNING → PATH_TRACKING<br/>시작 자세로(P1 → K13)"]
    PH --> D(["DONE"])
    L -->|"L4 시작 자세 모름"| D
    S -->|"S5 못 찾음<br/>task = SEARCH_VIEWPOINT"| PV["PATH_PLANNING → PATH_TRACKING<br/>다음 탐색 지점으로"]
    PV -->|"P1 → K4 도착"| S
    S -->|"S6 탐색 지점 소진"| D
```

물체 3개를 모두 넣는 순서(단위 시험 `full_run_three_objects`와 같다):

```
시작     W3: WAIT → SEARCH
물체 1   S1 → P1 → K2 → C7 → P1 → K3 → L3   → SEARCH
물체 2   S1 → P1 → K2 → C7 → P1 → K3 → L3   → SEARCH
물체 3   S1 → P1 → K2 → C7 → P1 → K3 → L4   → DONE
```

- 한 줄의 뜻: S1 → P1 → K2 물체까지 가기, C7 집음(후퇴 없이 바로 함으로), P1 → K3 재활용함까지 가기, L3·L4 넣음.
- 물체 1·2 뒤에 SEARCH로 가는 것은 시험에서 "이미 찾아 둔 물체 없음"으로 둔 경우다. 찾아 둔 물체가 있으면 L3에서 바로 PATH_PLANNING(task = OBJECT)으로 가고 S1을 건너뛴다. 시작 자세를 알면 L4 뒤 K12 → P1 → K13으로 돌아온다.
- 정지 스캔을 끈 실물 기본(`search.scan_at_stops` false)에서는 W3·K4·C9·R1·L3 등이 스캔 없이 기록으로 다음 일을 정한다. 그 결과 집을 물체·함으로 가면 행 ID는 S1·S2가 아니라 정한 행 그대로다(2026-12-09 고침, 전에는 S1·S2로 찍혀 L3이 안 보였다). 불명확 물체(S3)와 다음 탐색 지점(S5·S6)은 그 행으로 찍힌다.

재활용함 위치를 모르면 K5(task = BIN) 대신 SEARCH(`detect_bins`)로 가서 재활용함부터 찾는다(9.2.3 공통 규칙).

### 10.3 실패하면 어디로 가나

한도는 `config/mission.yaml`의 `planning_master.limits.*`다. 한도를 넘어도 대부분은 그 대상만 건너뛰고 미션을 계속한다. FAULT로 가는 것은 표의 마지막 열에 FAULT가 적힌 경우뿐이다.

| 상태 | 실패 | 다시 시도 (한도) | 한도를 넘으면 |
|---|---|---|---|
| SEARCH | 물체 없음(F10) | – | 다음 탐색 지점(S5). 지점이 없으면 DONE(S6) |
| SEARCH | 종류 불확실(F11) | 가까이 가서 다시 보기(S3 → K1 → SEARCH, `reobserve` 2회) | 그 물체 건너뜀(S4) |
| SEARCH | 카메라 자세 실패(F12), 시간 초과, 모듈 오류 | – | FAULT(S7–S9) |
| PATH_PLANNING | 경로 없음, 경로가 footprint와 충돌, 시간 초과 | 접근 방향 바꿈(P2·P7, `plan_attempts` 3방향) | 물체는 건너뜀(P3), 탐색 지점도 건너뜀(P4), 재활용함은 FAULT F40(P5) |
| PATH_PLANNING | 출발점이 장애물 칸(START_OCCUPIED) | 회전 빼내기 후 같은 방향으로 다시 계산(P6, 1회) | 위 줄과 같음 |
| PATH_TRACKING | 막힘, Nav2 실패, 시간 초과 | 재계획(K6–K8, `track_replans` 2회). 막힘이면 회전 빼내기 먼저 | FAULT F41(K9) |
| PATH_TRACKING | 후진 실패 | – | 후진을 건너뛰고 다음 단계로(K10) |
| PICK | 손이 닿지 않음 | 접근 자세를 다시 계산해 접근(C1, `fine_approach` 2회) | 잡기 불가와 같게(C2) |
| PICK | 잡기 불가(F20) | 다른 방향에서 접근(C4, `plan_attempts` 3방향) | 그 물체 건너뜀(C5) |
| PICK | 빈손(F21) | 제자리에서 다시 집기(C8, `grasp_retries` 3회) | 그 물체 건너뜀, SEARCH(C9) |
| PICK | 물체가 그 자리에 없음 / 종류 불확실 | SEARCH(C3) / 다시 보기(C6) | 다시 보기 소진이면 건너뜀 |
| PLACE | 재활용함이 안 보임·종류가 다름 | 검출로 찾은 재활용함이면 지우고 다시 찾기(L1) | 설정 좌표의 재활용함이면 FAULT F30(L2) |
| PLACE | 밖으로 떨어짐(F31) | 떨어진 물체를 새 물체로 등록, SEARCH(L5) | – |
| 운반 중 | 떨어뜨림(F22) | – | FAULT(G2, L6) |
| PICK·PLACE | 시간 초과, 모듈 오류(F90), H 코드 | – | FAULT(C10–C12, L7–L9) |

- 접근 방향 순서는 0°, +30°, −30°(한도 3). 같은 task 안에서 PATH_PLANNING 실패(P2)와 잡기 불가(C4)가 이 번호를 함께 쓴다.
- "건너뜀"은 target_planner가 그 물체를 UNREACHABLE로 표시한다는 뜻이다. 그다음은 이미 찾은 다른 물체가 있으면 그쪽으로, 없으면 SEARCH로 간다.

### 10.4 FAULT에서 다시 움직이기까지

```mermaid
flowchart TD
    F["하위 SM FAULT<br/>요청 취소 · 정지 · 팔 자세 복구"] -->|"R1 복구됨, F 코드, 3회 이내"| B{"들고 있나?"}
    B -->|"예"| PB["PATH_PLANNING 재활용함으로<br/>(위치 모르면 SEARCH)"]
    B -->|"아니오"| SS["SEARCH 제자리"]
    F -->|"R2 H 코드·F30·4번째 고장<br/>R3·R4 복구 실패"| NR["FAULT 유지<br/>recoverable = false"]
    NR -->|"H5"| HF["상위 SM FAULT<br/>action 취소, 바퀴 컨트롤러 끔"]
    HV["감시 위반·비상 정지"] -->|"H4"| HF
    HF -->|"hw.not_run → G1"| WT(["하위 SM WAIT<br/>context 유지"])
    WT --> MAN["사람이 원인 제거<br/>/hw/reset (H6) → IDLE<br/>/hw/start (H1) → RUN"]
    MAN -->|"hw.run"| WW{"W1–W3"}
    WW -->|"W1 목표 개수 달성"| DN(["DONE"])
    WW -->|"W2 그리퍼에 물체 있음(실측)"| PB
    WW -->|"W3"| SS
```

- 하위 SM FAULT 중에도 상위 SM은 RUN이다. 하위 SM이 혼자 복구를 시도하고, 못 할 때만 상위로 올린다.
- 고장 횟수(`fault_count`)는 WAIT를 거쳐도 남는다. 지우는 것은 `/mission/reset`(G3)뿐이다.
- `/mission/reset`은 어느 상태에서든 요청을 모두 취소하고 context를 지운 뒤 WAIT로 간다. 상위 SM이 RUN이면 다음 `hw.run`을 기다리므로, 다시 시작하려면 `/hw/stop` → `/hw/start`를 보낸다.

### 10.5 상태마다 하는 일과 돌아오는 이벤트

| 상태 | 맡는 모듈 | 실제로 부르는 것 | 돌아오는 이벤트 |
|---|---|---|---|
| WAIT | – | – | `hw.run` |
| SEARCH | search | 팔 관측 자세, joint1 회전, PC `Detect`, `map` 좌표로 등록 | `search.result` |
| PATH_PLANNING | path_planner | (`unstick`이면 회전 빼내기) Nav2 `ComputePathToPose`, footprint 검사 | `plan.result` |
| PATH_TRACKING | path_tracker | Nav2 `FollowPath`(NORMAL·APPROACH) 또는 `BackUp`(RETREAT), 막힘 감시 | `track.result`, `track.stuck` |
| PICK | pick | 정지 대기, 다시 관측, 집기 가능 검사, PC `ExecutePick` | `pick.result` |
| PLACE | place | 놓기 가능 검사, PC `ExecutePlace` | `place.result` |
| FAULT | (planning_master) | 요청 취소, 정지, 팔을 운반 또는 주행 자세로 | `recovery.result` |
| DONE | – | 팔을 주행 자세로, 결과 보고 | `/mission/reset`만 받음 |

모든 상태에서 제한 시간이 지나면 `<모듈>.timeout`, 결과가 비정상이면 `<모듈>.error`가 온다(9.2.1).

### 10.6 코드 안에서 이벤트가 지나는 길

```
 모듈 결과 (EventSink)       /hw/state 구독              /mission/reset 서비스
 search·planner·tracker·     RUN 진입 → hw.run           → mission.reset
 pick·place                  RUN 이탈 → hw.not_run
        └───────────────────────────┼───────────────────────────┘
                                    ▼
                 PlanningMaster::post()  → 이벤트 큐 (mutex)
                                    │  tick() 10 Hz, 큐를 한 번에 비움
                                    ▼
                 MissionStateMachine::handle(Event)       ROS 없는 순수 로직, gtest 대상
                    ├ 지난 요청의 결과면 버림 (request_id, 9.2.2 규칙 1)
                    ├ 전체 행 G1–G3 → 상태별 행
                    └ 맞는 행이 없으면 무시 (nullopt)
                                    │  Transition {from, to, row, reason, cancel_requests, run_entry}
                                    ▼
                 PlanningMaster::apply()
                    ├ cancel_requests → 모든 모듈 cancel()
                    ├ run_entry → enter(to): 새 request_id, 새 상태의 모듈 start(), 제한 시간
                    ├ /mission/events 발행 (행 ID와 이유, 새 상태 줄)
                    └ /mission/state 발행 (transient local)
```

- `enter()`는 새 `request_id`를 받아 그 상태의 모듈을 시작하고 제한 시간을 건다. 제한 시간이 지나면 모든 요청을 취소하고 `<모듈>.timeout`을 낸다. 운반 중(PATH_PLANNING·PATH_TRACKING) 그리퍼가 0.5 s 넘게 닫힌 값이면 `grip.lost`를 낸다(2026-12-03 구현, mock 미션 전체 시험 통과).
- R2–R4는 `run_entry = false`라서 FAULT에 머물러도 복구를 다시 하지 않는다.

