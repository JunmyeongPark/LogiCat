# logicat_mission

LogiCat의 상태 기계와 planning master입니다. 미로 바닥의 물체 3개를 찾아 집고, 종류에 맞는 재활용함에 넣는 흐름을 코드가 쥡니다. 인식(VLM)과 집기 동작(SmolVLA 등)은 action 서버로 불러 씁니다.

설계와 근거는 [docs/state-machine-design.md](../docs/state-machine-design.md)에 있습니다. 특히 9절 전이표가 코드의 기준입니다. 코드 주석의 행 ID(G1, S1, H4 …)가 그 표의 행입니다.

## 구조

```
상위 상태 기계 (Hardware)      IDLE / RUN / FAULT          hardware_state_machine 노드
   │ RUN일 때만
하위 상태 기계 (Mission)       WAIT · SEARCH · PATH_PLANNING · PATH_TRACKING · PICK · PLACE · FAULT · DONE
   │ state 전달 / 결과·FAULT 보고
Planning Master                planning_master 노드
   ├ target_planner   다음 목표, 접근 자세, 물체·재활용함 목록
   ├ path_planner     전진 경로(Nav2) / 후진은 path_tracker가 BackUp으로
   ├ path_tracker     Nav2 FollowPath에 주행 모드 전달, 막힘 감지
   ├ search           팔 회전 스캔 + 물체 검출
   ├ pick             집기 가능 검사 → 집기
   └ place            놓기 가능 검사 → 놓기
```

| 폴더 | 내용 | 설명 |
|---|---|---|
| `include/logicat_mission/state/`, `src/state/` | 공통 타입, 상위·하위 상태 기계 | [src/state/README.md](src/state/README.md) |
| `include/logicat_mission/planning/`, `src/planning/` | planning_master, target·path planner, path tracker | [src/planning/README.md](src/planning/README.md) |
| `include/logicat_mission/tasks/`, `src/tasks/` | search, pick, place | [src/tasks/README.md](src/tasks/README.md) |
| `src/main.cpp` | 실행 파일 `mission_node`. 노드 두 개(`hardware_state_machine`, `planning_master`)를 한 프로세스에서 돌림 | |
| `config/mission.yaml` | 실물 로봇(Pi) 파라미터 | |
| `launch/mission.launch.py` | `mission_node` 실행. `mock:=true`면 `test/mission_mock.yaml` | |
| `test/` | mock 통합 시험과 시험용 설정 | 아래 "시험" |

메시지·action 정의는 [logicat_interfaces](../logicat_interfaces/README.md)에 있습니다.

## 구현 상태 (2026-12-03)

| 부분 | 상태 |
|---|---|
| 하드웨어 상태 기계 | **완료.** 감시 항목, 전이 H1–H7, FAULT 동작. mock 시험 15항목 통과. 실물 시험 남음 |
| 미션 상태 기계 | **완료.** 전이표(설계 9.2.3) 전부, 정책 D1–D8은 제안대로. 단위 시험 57개 통과 |
| planning_master | 뼈대. 상위 상태 → 이벤트, `/mission/reset`, 상태·이벤트 발행, 취소. 상태 진입 때 모듈 시작은 TODO |
| target_planner, path_planner, path_tracker, search, pick, place | 뼈대(클래스와 함수 선언, TODO) |

## 빌드와 실행

```bash
cd ~/GIT/LogiCat                      # 작업 공간 (저장소는 src/)
colcon build --symlink-install --packages-select logicat_interfaces logicat_mission
source src/tools/lyrical_env.bash

ros2 launch logicat_mission mission.launch.py               # 실물 (config/mission.yaml)
ros2 launch logicat_mission mission.launch.py mock:=true    # robot.launch.py mode:=mock 과 함께
```

운영 명령:

```bash
ros2 service call /hw/start std_srvs/srv/Trigger     # IDLE -> RUN. 거부되면 message에 이유
ros2 service call /hw/stop std_srvs/srv/Trigger      # RUN -> IDLE
ros2 service call /hw/reset std_srvs/srv/Trigger     # FAULT -> IDLE (원인이 사라졌을 때만)
ros2 service call /mission/reset std_srvs/srv/Trigger  # 미션 처음부터
ros2 topic pub --once /estop std_msgs/msg/Empty      # 비상 정지 (H07, 리셋 전까지 유지)
ros2 topic echo /hw/state                            # 하드웨어 상태, 고장 목록, 배터리
ros2 topic echo /mission/state                       # 미션 상태와 상태 줄
ros2 topic echo /mission/events                      # 상태 전이 기록 (두 상태 기계 모두)
```

## 노드 입출력

| 노드 | 받는 것 | 내는 것 | 서비스 |
|---|---|---|---|
| `hardware_state_machine` | 감시 토픽(`/scan`, `/odom`, `/joint_states`), `/battery_state`, `/estop`, `/mission/state`, TF `map → odom`, controller_manager 목록 | `/hw/state`(transient local), `/mission/events` | `/hw/start`, `/hw/stop`, `/hw/reset` |
| `planning_master` | `/hw/state` (모듈이 붙으면 Nav2·인식·실행기 action 결과) | `/mission/state`(transient local), `/mission/events` | `/mission/reset` |

## 시험

mock 시험은 실물과 겹치지 않게 다른 도메인에서 로컬로만 돌립니다. 로봇은 움직이지 않습니다.

```bash
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_STATIC_PEERS
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock     # 터미널 1
ros2 launch logicat_mission mission.launch.py mock:=true                    # 터미널 2
python3 src/logicat_mission/test/hardware_mock_check.py                     # 터미널 3
```

`hardware_mock_check.py`는 가짜 `map → odom`을 직접 보내며 H1–H7, W3, G1을 차례로 확인하고, 항목마다 `[PASS]`/`[FAIL]` 한 줄을 냅니다. 실패가 있으면 종료 코드 1입니다.

미션 상태 기계 단위 시험(ROS 실행 불필요, 시험 이름 = 전이표 행 ID):

```bash
colcon build --symlink-install --packages-select logicat_mission --cmake-args -DBUILD_TESTING=ON
./build/logicat_mission/test_mission_state_machine          # 또는 colcon test --packages-select logicat_mission
```

## 주의

- 설정 파일에 빈 목록 `[]`을 쓰면 ROS 파라미터 타입을 정할 수 없어 노드가 바로 종료됩니다. 값이 생길 때까지 그 줄을 빼 둡니다(`target_planner.viewpoints`).
- FAULT에서는 바퀴 컨트롤러를 끄므로 `/odom`도 끊깁니다. `controllers.drive_topics`에 적은 토픽은 FAULT·리셋 검사에서 빠집니다. 바퀴 컨트롤러가 내는 토픽을 새로 감시하면 여기에도 추가하세요.
