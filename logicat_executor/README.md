# logicat_executor — IK 실행기 (최소판)

`ros2 run logicat_executor ik_executor` — 노드 하나가 `/execute_pick`·`/execute_place`(logicat_interfaces) 둘 다 맡습니다. 나중에 VLA 실행기로 바꿔도 같은 액션을 씁니다.

- IK: `sim/can_teacher_ik.py`의 ik()/fk()·관절 한계·PICK_VIEW_POSE를 `logicat_executor/arm_ik.py`로 옮김 (평면 4축, joint1 축 x = -0.080 m).
- 팔: `/arm_controller/follow_joint_trajectory` (joint1–4), 그리퍼: `/gripper_controller/follow_joint_trajectory` (gripper_left_joint 위치, 명령 범위 -0.003~0.0225 m).
- 잡음 확인: `/joint_states`의 gripper_left_joint 위치 > grip_closed + empty_margin.
- pick: 열기 → 접근점(뒤 7 cm, 위 4.5 cm) → 직선 하강 → 닫기 → 확인(F21) → 들기(뒤 3 cm, 위 9 cm) → 다시 확인. 닿지 않으면 F20. 끝 자세는 들기 자세(운반 자세는 미션이 옮김).
- place: 잡고 있지 않으면 F22 → 놓을 점 위 5 cm → 하강 → 열기 → 위로 복귀. 함은 `bin_release_z` 높이, "floor"는 마지막 grasp 높이 + 1 cm. 닿지 않으면 로봇 쪽으로 최대 8 cm 당겨 보고, 그래도 안 되면 F30.
- 제어기 없음·거부·시간 초과는 F90. 고장은 ABORTED + result.fault로 돌려줌(미션 action_call은 ABORTED 결과도 읽음).

매개변수 (기본값): `arm_action`, `gripper_action`, `joint_states` (/joint_states), `pick_action` (/execute_pick), `place_action` (/execute_place), `grip_open` 0.019, `grip_closed` -0.003, `empty_margin` 0.002, `default_timeout` 40 s, `move_time` 2.0 s, `segment_time` 1.2 s, `gripper_time` 1.0 s, `settle` 0.3 s, `bin_release_z` 0.25 m (**미확인**), `floor_release_z` 0 (0 = 마지막 grasp 높이 + `floor_clearance` 0.010), `default_grasp_z` 0.09.

못 한 것: `gripper_goal_current`는 쓰지 않음(JTC로는 전류 설정 불가), F31(함 밖으로 떨어짐)은 카메라가 없어 검출 안 함, `posture`·물체 yaw는 무시(위에서 잡기 한 가지), PICK_VIEW_POSE·관절 한계·TCP 길이는 sim 값이라 실물 확인 필요, mock 팔·실물 시험 안 함.

시험: `python3 -m pytest logicat_executor/test` (IK 4개).
