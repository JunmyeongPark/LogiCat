# logicat_executor — IK 실행기 (최소판)

`ros2 run logicat_executor ik_executor` — 노드 하나가 `/execute_pick`·`/execute_place`(logicat_interfaces) 둘 다 맡습니다. 나중에 VLA 실행기로 바꿔도 같은 액션을 씁니다.

- IK: `sim/can_teacher_ik.py`의 ik()/fk()·PICK_VIEW_POSE를 `logicat_executor/arm_ik.py`로 옮김 (평면 4축, joint1 축 x = -0.080 m). 관절 한계는 robot:=team과 robot:=mine이 겹치는 구간 `[[-1.52, 1.52], [-1.79, 1.57], [-1.08, 1.5707], [-0.567, 2.042]]` (07e77e4 기준, 어느 로봇의 제어기에서도 막히지 않게).
- 팔: `/arm_controller/follow_joint_trajectory` (joint1–4), 그리퍼: `/gripper_controller/follow_joint_trajectory` (gripper_left_joint 위치, 명령 범위 -0.003~0.0225 m).
- 잡음 확인: `/joint_states`의 gripper_left_joint 위치 > grip_closed + empty_margin.
- pick: 열기 → 접근점(뒤 7 cm, 위 4.5 cm) → 직선 하강 → 닫기 → 확인(F21) → 들기(뒤 3 cm, 위 9 cm) → 다시 확인. 닿지 않으면 F20. 끝 자세는 들기 자세(운반 자세는 미션이 옮김).
- place: 잡고 있지 않으면 F22 → 놓을 점 위 5 cm → 하강 → 열기 → 위로 복귀. 함은 `bin_release_z` 높이, "floor"는 마지막 grasp 높이 + 1 cm. 닿지 않으면 로봇 쪽으로 최대 8 cm 당겨 보고, 그래도 안 되면 F30.
- 제어기 없음·거부·시간 초과는 F90. 고장은 ABORTED + result.fault로 돌려줌(미션 action_call은 ABORTED 결과도 읽음).

매개변수 (기본값): `arm_action`, `gripper_action`, `joint_states` (/joint_states), `pick_action` (/execute_pick), `place_action` (/execute_place), `grip_open` 0.019, `grip_closed` -0.003, `empty_margin` 0.002, `default_timeout` 40 s, `move_time` 2.0 s, `segment_time` 1.2 s, `gripper_time` 1.0 s, `settle` 0.3 s, `bin_release_z` 0.25 m (**미확인**), `floor_release_z` 0 (0 = 마지막 grasp 높이 + `floor_clearance` 0.010), `default_grasp_z` 0.09.

못 한 것: `gripper_goal_current`는 쓰지 않음(JTC로는 전류 설정 불가), F31(함 밖으로 떨어짐)은 카메라가 없어 검출 안 함, `posture`·물체 yaw는 무시(위에서 잡기 한 가지), PICK_VIEW_POSE·관절 한계·TCP 길이는 sim 값이라 실물 확인 필요, mock 팔·실물 시험 안 함.

시험: `python3 -m pytest logicat_executor/test` (IK 4개).

## 실물 단독 시험 순서 (실물 도메인)

미션 없이 실행기만 실물에 붙여 보는 순서입니다. 앞 단계가 문제없을 때만 다음 단계로 갑니다. 모든 좌표는 `base_link`(x 앞, y 왼쪽, m)입니다. 아래 예상 위치는 `arm_ik.py`(sim 값)로 계산한 것이며, 실물에서 자로 재서 맞는지 봅니다.

관절 값과 예상 위치는 `robot:=team`·`robot:=mine` 둘 다 같습니다. 로봇마다 다른 모터 영점은 드라이버가 맞추고, 실행기 관절 한계는 두 로봇이 겹치는 구간이기 때문입니다(2단계 접근 자세 `[0, 0.088, 0.859, -0.347]`도 두 로봇 한계 안). bringup의 `robot:=`만 자기 로봇에 맞게 줍니다.

### 0. 준비

- Pi bringup(새 tmux 세션)이 떠 있고 `arm_controller`·`gripper_controller`가 active여야 합니다: `ros2 control list_controllers`.
- 팔 앞 0.4 m 안을 비웁니다. 한 사람은 팔 옆에서 대기합니다(아래 "멈추는 법").
- 첫 시험은 느리게, 그리퍼는 S1 설정과 같은 열림 값으로 띄웁니다. 기본 `grip_open` 0.019는 mission.yaml `grip.open_threshold` 0.020보다 작아서, 열린 빈손을 미션이 "쥐고 있음"으로 볼 수 있습니다. 그래서 실물에서는 `grip_open:=0.0215`(S1 열림 명령)로 띄웁니다.

```bash
export ROS_DOMAIN_ID=<로봇 도메인>   # 우리 로봇(PC–Pi)은 31
ros2 run logicat_executor ik_executor --ros-args \
  -p grip_open:=0.0215 -p move_time:=4.0 -p segment_time:=3.0 -p gripper_time:=1.5
```

- 다른 터미널에서 그리퍼 위치를 봅니다: `ros2 topic echo /joint_states` (gripper_left_joint 값).

### 1. 그리퍼만 열기·닫기 (팔은 안 움직임)

실행기 없이 그리퍼 제어기에 바로 보냅니다.

```bash
G='ros2 action send_goal /gripper_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory'
$G "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [0.0215], time_from_start: {sec: 2}}]}}"   # 열기
$G "{trajectory: {joint_names: [gripper_left_joint], points: [{positions: [-0.003], time_from_start: {sec: 2}}]}}"   # 닫기(빈손)
```

- 빈손으로 닫았을 때 위치가 −0.001 이하인지 봅니다(`grip_closed` −0.003 + `empty_margin` 0.002). 이 값보다 크면 실행기가 빈손을 "잡았음"으로 봅니다.
- 열었을 때 위치가 0.020(`open_threshold`)보다 큰지 봅니다.
- 캔·병·팩을 손으로 집게 사이에 넣고 닫아서 각 위치를 적습니다(캔 예상 ~0.016). 모두 −0.001보다 크고 0.020보다 작아야 합니다.

### 2. pick 접근 자세까지만 (내려가지 않음)

실행기 pick은 접근 자세 다음에 바로 내려가므로, 이 단계는 팔 제어기에 접근 자세만 보냅니다. 예시: 캔(높이 0.134 m, grasp 0.7 → 0.094 m)이 x 0.19, y 0에 있을 때의 접근 자세입니다.

```bash
ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint1, joint2, joint3, joint4], points: [{positions: [0.0, 0.088, 0.859, -0.347], time_from_start: {sec: 4}}]}}"
```

- 먼저 물체 없이 해서 집게가 차체·바닥에 닿지 않는지 봅니다. 예상 집게 끝(손가락 패드 사이) 위치는 x 0.12 m, 높이 0.139 m, 아래로 34°(pitch 0.6 rad)입니다.
- 실물 위치가 예상과 2 cm 넘게 다르면 3단계로 가지 말고 기록합니다. IK의 팔 길이·영점(TOOL 0.112, joint4)이 sim 값이라 맞춰야 합니다.
- 다른 좌표의 접근 자세는 `python3 -c "from logicat_executor import arm_ik; print(arm_ik.plan_pick(X, Y, Z)['pre'])"`로 구합니다(None이면 닿지 않음 = F20).

### 3. 바닥 물체 1개 pick

캔 1개를 x 0.19, y 0에 세워 둡니다. 실행기 기준으로는 x 0.10–0.25(y 0)이 닿고, 0.30은 닿지 않습니다(F20).

```bash
ros2 action send_goal --feedback /execute_pick logicat_interfaces/action/ExecutePick \
  "{object_class: can, object_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.19, y: 0.0}}}, grasp_height: 0.094, timeout: 40.0}"
```

- 순서: 열기 → 접근 자세 → 직선 하강(집게 끝 x 0.194 m, 높이 0.094 m) → 닫기 → 확인 → 들기(x 0.16 m, 높이 0.184 m) → 재확인.
- 결과의 `gripper_position`을 1단계에서 손으로 잰 값과 비교합니다. 빈손이면 F21이 나와야 합니다(물체 없이 한 번 해 봐도 됩니다).
- 끝나면 팔은 들기 자세에 남습니다(미션에서는 미션이 운반 자세로 옮깁니다).

### 4. 함 높이에서 place

3단계에서 쥔 채로, 함 입구 가운데가 x 0.25, y 0에 오게 함을 놓습니다(mission `place.bin_distance` 0.25). 먼저 `bin_release_z`를 정합니다(아래 "먼저 잴 값"). 실행기를 그 값으로 다시 띄우면 마지막 grasp 높이를 잊으니, 1–3단계 전에 미리 넣어 두는 것이 좋습니다(`-p bin_release_z:=...`).

```bash
ros2 action send_goal --feedback /execute_place logicat_interfaces/action/ExecutePlace \
  "{object_class: can, bin_class: can, place_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.25, y: 0.0}}}, timeout: 40.0}"
```

- 순서: 쥐고 있는지 확인(빈손이면 F22) → 놓을 점 위 5 cm → 하강 → 열기 → 위로 복귀.
- x 0.25에서 놓을 수 있는 높이는 0.05–0.27 m입니다(위 5 cm 지점까지 닿아야 함). `bin_release_z`가 이보다 높으면 실행기가 놓을 점을 로봇 쪽으로 최대 8 cm 당기므로, 물체가 함 앞 테두리에 걸릴 수 있습니다. 로그의 `short` 값이 0이 아니면 함을 더 가까이 두거나 `bin_distance`를 줄여야 합니다.
- 물체가 함에 들어갔는지(F31)는 실행기가 보지 않습니다. 눈으로 확인합니다.

### 5. floor 내려놓기

다시 3단계로 캔을 쥔 뒤, 앞 0.16 m(mission `place.floor_x`) 바닥에 내려놓습니다.

```bash
ros2 action send_goal --feedback /execute_place logicat_interfaces/action/ExecutePlace \
  "{object_class: can, bin_class: floor, place_pose: {header: {frame_id: base_link}, pose: {position: {x: 0.16, y: 0.0}}}, timeout: 40.0}"
```

- 놓는 높이는 같은 실행기 프로세스의 마지막 pick grasp 높이 + 1 cm(예시 0.104 m)입니다. 실행기를 다시 띄웠으면 `default_grasp_z` 0.09 + 1 cm = 0.10 m를 씁니다.
- 바닥에서 떨어뜨리는 높이가 크면 `floor_clearance`를 줄이고, 바닥을 누르면 늘립니다.

### 멈추는 법

1. **보통:** `send_goal` 터미널에서 Ctrl-C → 목표 취소 → 실행기가 팔 궤적을 취소 → 팔은 그 자리에 멈춥니다(취소된 궤적은 현재 위치 유지).
2. 실행기 노드를 Ctrl-C로 끄면 **이미 보낸 한 구간은 끝까지 움직입니다**(구간 길이 = 위 설정의 move_time 4 s·segment_time 3 s·gripper_time 1.5 s 이하). 급할 때는 1번을 씁니다.
3. **비상:** 팔을 손으로 받친 채 Pi bringup tmux에서 C-c(토크가 꺼져 팔이 떨어지므로 먼저 받침), 그래도 안 되면 전원 스위치.

### 실물에서 먼저 잴 값

| 값 | 재는 법 | 어디에 쓰나 |
|---|---|---|
| 빈손 닫힘 위치 | 1단계 닫기 뒤 `/joint_states` | −0.001 이하여야 함(실행기 `grip_closed`+`empty_margin`, mission `grip.closed`·`empty_margin`) |
| 열림 위치 (명령 0.0215) | 1단계 열기 뒤 | mission `grip.open_threshold` 0.020보다 커야 함 |
| 캔·병·팩 쥔 위치 | 1단계에서 손으로 넣고 닫기, 3단계 결과 `gripper_position` | −0.001 < 값 < 0.020이어야 함 → 아니면 `open_threshold`·`empty_margin` 조정 |
| 함 입구 높이 H | 바닥에서 함 테두리 위까지 자로 | `bin_release_z` |
| `bin_release_z` | H + 물체가 집게 아래로 매달린 길이(물체 높이 × 0.3, 캔 0.040) + 여유 0.03 | 실행기 매개변수. x 0.25에서는 0.27 이하여야 당기지 않음 |
| 접근 자세 집게 끝 위치 | 2단계에서 자로 (예상 x 0.12, 높이 0.139) | IK 영점·TOOL 길이 확인 |
| 각 물체 높이 | 자로 | mission이 보내는 `grasp_height` = 높이 × 0.7 |
