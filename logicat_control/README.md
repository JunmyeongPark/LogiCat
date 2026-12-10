# logicat_control — control_master (주행 · 팔)

계획 문서 6장(Control)의 S2·S3·S3-A. ROS 노드는 `control_master` 하나뿐이고, 하위 모듈은 ROS를 모르는 계산만 합니다.
콜백은 받은 것을 저장만 하고, 계산은 모두 50 Hz tick에서 `core.ControlCore.tick(now, robot, inputs)`가 합니다.

## 모듈

| 파일 | 하는 일 |
|---|---|
| `control_master.py` | 노드. 구독·발행·TF·액션 클라이언트 전부. 받은 값을 `RobotState`·`Inputs`로 넘기고 결과를 발행 |
| `core.py` | 상태 기계: IDLE / TURN / TRACK / MOVE / ALIGN + 팔 상태 기계(병렬). STOP·`/estop`·새 goal·실패 → 0 명령 5번 |
| `lateral_controller.py` | 우리 PP (`pp_controller.py`의 계산 그대로): 1 cm 재표본, 앞으로만 찾는 가장 가까운 점, L_d 0.12 (`curv` 모드도), carrot·alpha·곡률 → ω, 옆 오차, 출발 제자리 회전. REVERSE는 방향 +180°, v 부호 반대 |
| `longitudinal_controller.py` | 모드별 속도(NORMAL 0.20, APPROACH 0.04, REVERSE 0.05, STRAIGHT 0.10/0.05, SPIN 0.6 rad/s), 끝 0.40 m 앞 감속, 바퀴 한계 0.23 m/s(v·ω 같이 축소), 가속 제한(3.0 m/s², 3.5 rad/s², 0 = 끔) |
| `goal_checker.py` | 도착: NORMAL 0.25 m → 방향 0.25 rad, APPROACH·`precise_end` 0.02 m → 0.05 rad, REVERSE 0.02 m. 마지막 점을 지나쳐도 도착 |
| `progress_checker.py` | 옆 오차 > 0.20 m → 106. 진행 없음(105)·시간 예산(107)은 만들어 두고 끔(0) |
| `arm_controller.py` | ArmGoal: POSE(drive/observe/carry/bin_look, joint1 지정), PICK·PLACE(`ik_executor` 순서와 F20/F21/F22/F30/F90 그대로), GRIP. `arm.pick_method: ik / vla / dwell` (vla는 아직 F90. dwell은 팔을 안 뻗고 그리퍼만 `dwell_hold`(0.010, 쥠으로 읽힘)로 닫았다가 성공, 놓기는 그 자리에서 열고 닫음: 상태기계 시험용) |
| `gripper_controller.py` | 열기·닫기 궤적, 잡음 판정(`gripper_left_joint` > grip_closed + empty_margin) |
| `arm_ik.py` | `logicat_executor/arm_ik.py` 그대로 복사 (IK, pick/place 경유점) |
| `robot_state.py` | master가 채우는 데이터: 위치(TF)와 관절 값 |

## 토픽 · 액션

| 방향 | 이름 | 형식 |
|---|---|---|
| 받음 | `/track/goal` | `logicat_interfaces/TrackGoal` (reliable) |
| 받음 | `/arm/goal` | `logicat_interfaces/ArmGoal` (reliable) |
| 받음 | `/estop` | `std_msgs/Empty` → 주행·팔 모두 CANCELED |
| 받음 | `/joint_states`, TF `map → base_footprint` | 위치가 `core.data_timeout`(0.5 s)보다 오래되면 0 명령 보내며 기다림(실패 아님) |
| 냄 | `/cmd_vel_smoothed` | `geometry_msgs/TwistStamped` (frame base_footprint) → collision_monitor. IDLE이면 아무것도 안 보냄 |
| 냄 | `/track/status`, `/arm/status` | reliable, transient_local depth 10 (`status_depth`). RUNNING 10 Hz, 끝 상태 한 번 |
| 액션 | `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory` | `control_msgs/FollowJointTrajectory` |

받는 쪽(planning)도 status 구독 depth를 10 이상으로 둡니다(planning_master는 20). 새 goal로 바꿀 때 앞 goal의 CANCELED와 새 goal의 RUNNING이 같은 tick에 나가므로, depth 1이면 앞의 것을 잃습니다.

## 매개변수

전부 `config/control.yaml`에 있습니다(모듈 dataclass 기본값과 같음, 시험으로 확인). 이름은 `섹션.이름`: `core.*`, `lateral.*`, `longitudinal.*`, `goal.*`, `progress.*`, `arm.*`, `gripper.*`, 그리고 `frames.*`, `topics.*`, `actions.*`.
실물 첫 주행은 `longitudinal.v_normal:=0.08`로 시작합니다(계획 S8). 그리퍼 기본값은 실물 값(open 0.0215, closed −0.003, margin 0.002).

```bash
ros2 launch logicat_control control.launch.py
ros2 run logicat_control control_master --ros-args --params-file <yaml> -p longitudinal.v_normal:=0.08
```

## 시험

```bash
source /opt/ros/lyrical/setup.bash && source ~/logicat_ws/install/setup.bash
python3 -m pytest ~/LogiCat/logicat_control/test -q
cd ~/logicat_ws && colcon test --packages-select logicat_control && colcon test-result --verbose
```

- `test_lateral_longitudinal.py`: 가속 제한을 끄고, 직선·호·S 경로의 기록 자세에서 `pp_controller.PurePursuit.step`과 같은 (v, ω) (1e-9, 출발 제자리 회전 포함, 모듈 단독과 `ControlCore` 전체 둘 다).
- `test_core.py`: 가상 로봇(지연 63 ms, 시정수 40 ms, 이득 0.99, 50 Hz)으로 NORMAL·APPROACH 전환·REVERSE·STRAIGHT±·SPIN±·STOP·`/estop`·새 goal 교체·위치 끊김·옆 오차 106·빈 경로 103·IDLE 무발행·RUNNING 10 Hz.
- `test_arm.py`: 가짜 궤적 실행기로 POSE(시간 = 가장 많이 도는 관절 / 0.6 rad/s), PICK 성공·F21·F20, PLACE F22·F30·성공, GRIP, STOP, VLA F90.
- `test_arm_ik.py`: `logicat_executor`의 IK 시험 그대로.

못 한 것: 실물·Gazebo 시험 안 함. pp_follower의 "AMCL fix + odom" 위치 합성은 옮기지 않고 TF `map → base_footprint`만 씀. PICK의 `posture`·`yaw`는 `ik_executor`처럼 무시(위에서 잡기 한 가지).
