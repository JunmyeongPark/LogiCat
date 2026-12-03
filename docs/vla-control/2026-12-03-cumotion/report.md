# cuMotion 실물 연결 1단계: 자세 이동 계획 (2026-12-03)

**결론:** 이 로봇의 현재 URDF로 cuMotion 계획 모델을 다시 만들었다. MoveIt(RViz)에서 cuMotion으로 관측 자세 → home **Plan 성공**(사용자 확인). Execute는 하지 않았다.

## 한 것
- **계획 모델 재생성:** `tools/export_urdf.py` → `isaac_ros/prepare_planner.py`(그리퍼 0.01 고정). 결과는 `~/.cache/logicat/planner/arm.{urdf,xrdf}`에 있고 저장소에는 넣지 않았다. joint1 ±1.62, joint3 −1.08, joint4 2.083, 손목 카메라·브래킷 충돌 구가 들어갔다.
- **MoveIt 플러그인 재빌드:** 설치된 `isaac_ros_cumotion_moveit`는 MoveIt 2.15.0용이라 2.15.2에서 move_group이 죽었다(`libmoveit_planning_interface.so.2.15.0` 없음). `isaac_ros/build_moveit_plugin.sh`로 다시 빌드했고, 결과는 `~/workspaces/.cumotion-build/install`에 있다.
- **바닥:** `tools/add_floor.py`가 MoveIt 장면에 바닥 상자를 넣는다(base_footprint 기준 x 0.13~0.83 m, y ±0.6 m, 윗면 z 0). 바닥 전체를 넣으면 바퀴와 차체가 닿아 모든 자세가 충돌로 판정되어 앞쪽만 덮는다. cuMotion의 장면 파일(`moveit_collision_objects_scene_file`)로 넣는 방식은 `Missing header`로 거부됐다.

## 실행 순서 (PC, 터미널마다 Cyclone 환경 export)
1. `ros2 launch isaac_ros_cumotion isaac_ros_cumotion.launch.py cumotion_action_server.urdf_file_path:=$M/arm.urdf cumotion_action_server.xrdf_file_path:=$M/arm.xrdf` (`M=~/.cache/logicat/planner`)
2. `source ~/workspaces/.cumotion-build/install/local_setup.bash` 뒤에 `ros2 launch turtlebot3_manipulation_moveit_config move_group.launch.py cumotion:=true`
3. `python3 tools/add_floor.py`
4. RViz Context → Planning Library `cuMotion`, Goal `home`, Plan

PC 작업공간에서는 bringup 패키지를 빌드할 수 없다(Pi 하드웨어 드라이버 의존). 그래서 `gpu.launch.py profile:=cumotion` 대신 1번을 직접 실행한다.

## 남은 것
- 궤적이 바닥 상자를 피하는지 일부러 확인하는 시험(바닥 가까운 목표)과 Execute는 하지 않았다.
- 충돌 구가 실제보다 크다(그리퍼 쪽 반지름 약 3 cm). 바닥 가까이 집는 자세가 충돌로 거부될 수 있다.
- **VLA 출력 궤적 검사:** cuMotion ROS 액션에는 궤적 검사 기능이 없다. libcumotion C++의 `RobotWorldInspector`(서버 로그에도 "Robot-world inspector initialized")로 검사 노드를 만들어 A3에 붙인다.

## 2단계: VLA 출력 궤적 충돌 검사 (2026-12-03)
- `isaac_ros/cumotion_check/`: libcumotion의 `RobotWorldInspector`를 C로 감싼 라이브러리(`build.sh`)와 Python 래퍼(`cumotion_check.py`, ctypes). 관절값 묶음(N×4)을 넣으면 점마다 **자기 충돌, 바닥 충돌, 팔(link2부터)과 바닥 사이 최소 거리**를 돌려준다. 플래너와 같은 구 모델, `add_floor.py`와 같은 바닥 상자를 쓴다.
- **모델 수정:** 손목 브래킷·카메라 구가 link4와 늘 겹쳐서 home에서도 자기 충돌로 나왔다. `prepare_planner.py`의 무시 목록에 이 두 쌍을 넣고 모델을 다시 만들었다. cuMotion 서버도 다음 실행부터 고친 모델을 쓴다.
- **바닥 거리:** 차체 구가 바닥과 3 cm 거리로 늘 가장 가까워서 팔의 거리를 가렸다. 그래서 움직이는 링크의 구만 센다.
- **결과(`tests/test_cumotion_check.py`):** home, observe, 시뮬 시작 자세는 충돌 없음. 팔을 멀리 앞으로 숙인 자세(0, 1.2, 0, 1.2)는 바닥 충돌(−0.019 m). 팔을 차체 가까이 접어 내리면 그리퍼·손목이 차체 윗면과 Pi 카메라에 닿는다고 나오는데, 기하로 보아 실제 충돌로 판단한다(RViz로 눈 확인은 안 함).
- 그리퍼는 모델에서 0.01 m로 고정이라 그리퍼 벌림 변화는 검사하지 않는다. 50점 묶음 검사 시간은 재지 않았다.
