# logicat_mission

LogiCat의 상태 기계와 planning master입니다. 미로 바닥의 물체 3개를 찾아 집고, 종류에 맞는 재활용함에 넣는 흐름을 코드가 쥡니다. 인식(VLM)과 집기 동작(SmolVLA 등)은 action 서버로 불러 씁니다.

설계와 근거는 [docs/state-machine-design.md](../docs/state-machine-design.md)에 있습니다. 미션 순서(함까지 먼저 가며 기록 → 배달 → frontier 탐색 → 복귀)는 [docs/mission-flow.md](../docs/mission-flow.md)에 있습니다. 특히 9절 전이표가 코드의 기준입니다. 코드 주석의 행 ID(G1, S1, H4 …)가 그 표의 행입니다.

## 구조

```
상위 상태 기계 (Hardware)      IDLE / RUN / FAULT          hardware_state_machine 노드
   │ RUN일 때만
하위 상태 기계 (Mission)       WAIT · SEARCH · PATH_PLANNING · PATH_TRACKING · PICK · PLACE · FAULT · DONE
   │ state 전달 / 결과·FAULT 보고
Planning Master                planning_master 노드
   ├ target_planner   다음 목표, 접근 자세, 물체·재활용함 목록
   ├ coverage         카메라로 본 바닥 지도(/coverage)와 frontier 목표
   ├ grid             map + LiDAR + camera 층, 주행용·회전용 패딩(실측할 값)
   ├ path_planner     주행 격자 위 8방향 A*
   ├ path_tracker     control 창구: TrackGoal / TrackStatus, 주행 중 재검사, 막힘 감지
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
| `config/mission.yaml` | 실물 미션 파라미터(미션은 PC에서 돈다) | |
| `config/maze.example.yaml` | 미로 값 틀(`viewpoints`, `bin_poses`, `home_pose`). 사본을 채워 `maze:=`로 준다 | |
| `config/real_detect.example.yaml`, `config/real_executor.example.yaml` | `/detect` 서버·집기/놓기 실행기 매개변수 틀(`tag_size`, `bin_release_z` 등 실측할 값). 사본을 `detect_params:=`·`executor_params:=`로 준다 | |
| `launch/mission.launch.py` | `mission_node` 실행. `mock:=true`면 `test/mission_mock.yaml` | |
| `launch/real.launch.py` | 실물 PC: `mission_node` + `/detect`(logicat_perception) + `/execute_pick`·`/execute_place`(logicat_executor) | [docs/real-robot-bringup.md](../docs/real-robot-bringup.md) |
| `test/` | mock 통합 시험, 가짜 세계 미션 시험(`mission_flow_world.py`), 시험용 설정 | 아래 "시험" |

메시지·action 정의는 [logicat_interfaces](../logicat_interfaces/README.md)에 있습니다.

## 구현 상태 (2026-12-03, 실물 줄은 2026-12-08)

| 부분 | 상태 |
|---|---|
| 하드웨어 상태 기계 | **완료.** 감시 항목, 전이 H1–H7, FAULT 동작. mock 시험 15항목 통과. 실물 시험 남음 |
| 미션 상태 기계 | **완료.** 전이표(설계 9.2.3) 전부, 정책 D1–D8은 제안대로. 단위 시험 58개 통과 |
| planning_master | **완료.** 상태 진입 동작, 상태별 시간 제한, 운반 중 그리퍼 감시(`grip.lost`), FAULT 복구(팔 자세), 상태 줄 |
| target_planner, path_planner, path_tracker, search, pick, place | **완료.** mock 미션 전체 시험(`test/mission_mock_world.py`) 세 경우 통과: 정상, 빈손 재시도, 막힘 |
| PC 쪽 action 서버 | **있음.** `/detect`는 `logicat_perception`, `/execute_pick`·`/execute_place`는 `logicat_executor`(IK 최소판). `launch/real.launch.py`가 미션과 같이 띄운다. 둘 다 실물 미시험 |
| 실물에서 남은 것 | 실물 시험 전부(하드웨어 상태 기계 H1–H7 포함, [docs/real-robot-test-guide.md](../docs/real-robot-test-guide.md)). 로봇·미로마다 정할 값: 탐색 지점·재활용함 좌표(`maze.yaml`), 태그 크기 `tag_size`, 함 입구 높이 `bin_release_z`. Nav2 APPROACH 모드(`planning/path-planner` 브랜치) |

## 빌드와 실행

```bash
cd <작업공간>                          # colcon 작업 공간 (저장소는 그 아래 src/)
colcon build --symlink-install --packages-select logicat_interfaces logicat_mission logicat_perception logicat_executor
source src/tools/lyrical_env.bash

ros2 launch logicat_mission mission.launch.py mock:=true    # robot.launch.py mode:=mock 과 함께 (아래 "시험")
```

실물(PC). Pi bringup·Nav2와 PC Cartographer가 먼저 떠 있어야 한다. 순서·터미널 설정은 [docs/real-robot-bringup.md](../docs/real-robot-bringup.md)에 있고, 처음이면 [docs/real-robot-test-guide.md](../docs/real-robot-test-guide.md)(팀원 로봇용 단계·통과 기준)를 따른다.

```bash
ros2 launch logicat_mission real.launch.py hardware_only:=true     # H1–H7 하드웨어 감시만, 아무것도 안 움직임
ros2 launch logicat_mission real.launch.py maze:=$HOME/maze.yaml \
  detect_params:=$HOME/real_detect.yaml executor_params:=$HOME/real_executor.yaml   # 미션 + 두 서버
```
- `maze.yaml`, `real_detect.yaml`, `real_executor.yaml`은 `config/*.example.yaml`을 저장소 밖에 복사해 자기 로봇·미로 값으로 채운 것이다. 매개변수 파일은 빼도 된다(예시와 같은 기본값).
- `mission.launch.py`(config/mission.yaml만)도 실물에서 뜨지만 `/detect`·실행기 서버를 띄우지 않는다.

가짜 세계(로봇 없이 실제 `mission_node`로 미션 전체, 로컬 전용, 기본 도메인 88):

```bash
python3 src/logicat_mission/test/mission_flow_world.py --scenario p3              # 팀 미로, 물체 3개
python3 src/logicat_mission/test/mission_flow_world.py --scenario all             # 시나리오 전부
python3 src/logicat_mission/test/mission_flow_world.py --scenario p3_random --seed 7   # 무작위 배치
```
- DONE(3개 넣고 복귀)이면 종료 코드 0이다. 다른 작업과 겹치지 않게 `ROS_DOMAIN_ID`를 바꿔 줄 수 있다.
- 무작위 시나리오와 Isaac Sim 화면은 [docs/sm-scenario-random.md](../docs/sm-scenario-random.md)에 있다.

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
ros2 topic echo /mission/objects                     # 물건 목록 (FloorObjectArray: 종류·위치·status DETECTED/CONFIRMED/PICKED/PLACED/UNREACHABLE)
ros2 topic echo /mission/bins                        # 함 목록 (RecycleBinArray: 배열 순서 = 함 번호, 재질·source·tag_id, checked)
```

## 노드 입출력

| 노드 | 받는 것 | 내는 것 | 서비스 |
|---|---|---|---|
| `hardware_state_machine` | 감시 토픽(`/scan`, `/odom`, `/joint_states`), `/battery_state`, `/estop`, `/mission/state`, TF `map → odom`, controller_manager 목록 | `/hw/state`(transient local), `/mission/events` | `/hw/start`, `/hw/stop`, `/hw/reset` |
| `planning_master` | `/hw/state`, `/odom`, `/joint_states`, `/scan`, TF `map → base_link`·카메라, `/cmd_vel_nav`·`/cmd_vel`(막힘 감지) | `/mission/state`(transient local), `/mission/events`, `/mission/objects`·`/mission/bins`(transient local, 바뀔 때만), `/floor_objects/obstacles` | `/mission/reset` |

`planning_master`가 부르는 action·서비스:
- Nav2: `/compute_path_to_pose`, `/is_path_valid`, `/follow_path`, `/backup`, `/spin`
- 팔: `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory`
- PC: `/detect`, `/execute_pick`, `/execute_place`

이름은 모두 `config/mission.yaml` 파라미터이고, Nav2와의 약속은 설계 4.7절에 있습니다.

## 시험

mock 시험은 실물과 겹치지 않게 다른 도메인에서 로컬로만 돌립니다. 로봇은 움직이지 않습니다.

```bash
export ROS_DOMAIN_ID=97 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_STATIC_PEERS
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=mock     # 터미널 1
ros2 launch logicat_mission mission.launch.py mock:=true                    # 터미널 2
python3 src/logicat_mission/test/hardware_mock_check.py                     # 터미널 3
```

`hardware_mock_check.py`는 가짜 `map → odom`을 직접 보내며 H1–H7, W3, G1을 차례로 확인하고, 항목마다 `[PASS]`/`[FAIL]` 한 줄을 냅니다. 실패가 있으면 종료 코드 1입니다.

미션 전체 mock 시험은 터미널 3에서 `hardware_mock_check.py` 대신 아래를 돌립니다.

```bash
python3 src/logicat_mission/test/mission_mock_world.py --scenario normal    # 또는 miss, stuck
```

- 가짜 세계가 맡는 것:
  - 로봇 위치(`map → odom`)
  - Nav2(경로 계산, 경로 검사, 추종, 후진, 회전)
  - PC 인식(`Detect`: 실제 카메라 TF로 물체를 카메라 좌표에 찍음)
  - 집기·놓기 실행기
- 팔과 그리퍼는 mock의 실제 컨트롤러입니다.
- 물체 3개 가운데 하나는 시작 위치에서 보이지 않습니다. 그래서 탐색 지점(`test/mission_mock.yaml`)까지 갑니다.
- 결과: `/hw/start`를 보낸 뒤 DONE 3/3이면 `[PASS]`이고, 거친 행 ID 순서를 출력합니다.

| 시나리오 | 확인하는 행 | 2026-12-03 결과 |
|---|---|---|
| `normal` | W3 S1 P1 K2 C7 K5 P1 K3 L3 K5 … S5 P1 K4 S1 … L4 K5 | DONE 3/3, 행 30개 |
| `miss` | 물체마다 첫 집기 F21 → C8 → C7 | DONE 3/3 |
| `stuck` | 첫 주행 막힘 → K6(회전 빼내기 34°) → P1 | DONE 3/3 |

단위 시험(ROS 실행 불필요):

```bash
colcon build --symlink-install --packages-select logicat_mission --cmake-args -DBUILD_TESTING=ON
./build/logicat_mission/test_mission_state_machine   # 전이표 58개, 시험 이름 = 행 ID
./build/logicat_mission/test_floor_geometry          # 카메라 검출 -> map, TF pitch가 41° 틀려도 맞는지
# 또는 colcon test --packages-select logicat_mission
```

같은 컴퓨터에서 다른 작업이 mock·Isaac을 같은 도메인으로 돌리면 TF가 섞입니다(2026-12-03, 도메인 97에서 시뮬레이션 시각의 TF가 섞여 들어옴). 겹치지 않는 도메인을 쓰세요.

## 주의

- 설정 파일에 빈 목록 `[]`을 쓰면 ROS 파라미터 타입을 정할 수 없어 노드가 바로 종료됩니다. 값이 생길 때까지 그 줄을 빼 둡니다(`target_planner.viewpoints`, `bin_classes`, `bin_poses`).
- 시작할 때 그리퍼가 반쯤 닫혀 있으면(닫힘 + 0.002 m ~ 0.015 m) "들고 있음"으로 보고 W2로 갑니다(D7). 시작 전에 그리퍼를 완전히 열거나 닫아 두세요.
- PC 쪽 서버가 없으면 SEARCH가 2 s 뒤 F90으로 FAULT가 됩니다. 복구 뒤 다시 SEARCH를 하다가 세 번이 넘으면 상위 FAULT로 갑니다.
- FAULT에서는 바퀴 컨트롤러를 끄므로 `/odom`도 끊깁니다. `controllers.drive_topics`에 적은 토픽은 FAULT·리셋 검사에서 빠집니다. 바퀴 컨트롤러가 내는 토픽을 새로 감시하면 여기에도 추가하세요.
