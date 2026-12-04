# Nav2 주행 모드 (NORMAL · APPROACH · RETREAT)

2026-12-03, `planning/path-planner` 브랜치. 상태 기계(path_planner, path_tracker, target_planner)가 Nav2를 부르는 방법과 그에 맞춰 바꾼 Nav2 설정(`turtlebot3_manipulation_bringup/config/nav2.yaml`)을 정리한다. 이름은 [state-machine-design.md](state-machine-design.md) 4.7 표와 `logicat_mission/config/mission.yaml`을 따른다(2026-12-03 확인: 모두 같음). 시험 도구는 [tools/dev/README.md](../tools/dev/README.md)의 "Nav2 주행 모드 시험"에 있다.

## 1. 한눈에 보기

| 모드 | 부르는 법 | controller | goal checker | progress checker |
|---|---|---|---|---|
| NORMAL | `/follow_path` | `FollowPath`: MPPI, 실물 설정 0.08 m/s · 0.4 rad/s | `general_goal_checker`: 0.25 m / 0.25 rad | `progress_checker`: 20 s 안에 0.5 m 또는 0.5 rad |
| APPROACH | `/follow_path` | `Approach`: MPPI 0.04 m/s · 0.2 rad/s, 후진 없음 | `precise_goal_checker`: 0.02 m / 0.05 rad | `approach_progress_checker`: 20 s 안에 0.05 m 또는 0.2 rad |
| RETREAT | `/backup` | behavior_server `BackUp` | – | – |

경로는 `/compute_path_to_pose`(`planner_id` = `GridBased`)로 만든다. `GridBased`는 2026-12-03부터 Smac State Lattice다(7절).

## 2. 모드 고르기

- `FollowPath` 목표에 `controller_id`, `goal_checker_id`, `progress_checker_id` **세 개를 모두** 넣는다. 세 목록 모두 플러그인이 둘이 되었기 때문에, controller_server는 빈 id를 받으면 목표를 거부한다(`goalReceived` → `findGoalCheckerId`). `path_handler_id`는 플러그인이 하나라 비워도 된다.
- 달리는 중에 같은 경로로 새 `FollowPath` 목표를 보내면 앞 목표를 대신한다. 이때 controller, goal checker, progress checker가 새 id로 바뀌고, 진행 검사는 처음부터 다시 센다.
- `NavigateToPose`(행동 트리)로 보낼 때는 NORMAL이다. 이 저장소의 트리 세 개(`navigate_to_pose.xml`(기본), `navigate_to_pose_no_backup.xml`, `navigate_to_pose_no_backup_replan.xml`)는 세 id를 모두 넘긴다. Nav2 기본 트리는 checker id를 넘기지 않아 FollowPath가 매번 거부되므로 쓰지 않는다. 트리에서도 선택 토픽(`controller_selector`, `goal_checker_selector`, `progress_checker_selector`, `std_msgs/String`, reliable + transient_local)으로 모드를 바꿀 수 있다(`tools/dev/pi_nav2_load.sh`의 `MODE=approach`).

## 3. APPROACH

물체는 바퀴축 앞 0.13–0.20 m에 와야 팔이 닿는다(4.1). 그래서 마지막 0.30 m는 느리게 가고 2 cm, 0.05 rad 안에서 멈춘다.

- **바꾸는 시점**: NORMAL로 가다가 `min(남은 경로 길이, 목표까지 직선 거리) ≤ 0.30 m`가 되면 같은 경로로 APPROACH 목표를 보낸다. 경로가 목표 앞에서 휘면 직선 거리는 이미 0.25 m 안인데 남은 경로는 0.30 m보다 길 수 있다. 그러면 NORMAL의 검사기(0.25 m)가 먼저 "도착"을 낼 수 있다. NORMAL이 먼저 성공으로 끝나도 APPROACH 목표를 이어서 보낸다.
- **경로 끝 = 목표**: goal checker는 경로의 마지막 자세를 목표로 본다. 계획기는 목표에 정확히 갈 수 없으면 `tolerance` 안에서 가장 가까운 끝으로 경로를 돌려준다(Lattice 0.25 m, NavFn 0.5 m). 그러면 APPROACH는 엉뚱한 곳에서 "도착"한다. 경로를 받으면 끝 자세가 접근 자세와 같은지(1 cm, 0.05 rad 안) 확인한다.
- **Approach 설정**: FollowPath의 사본이고 `Approach:` 표시가 붙은 줄만 다르다. `vx_max` 0.04, `vx_min` 0(뒤를 못 보므로 후진 안 함), `wz_max` 0.2, 샘플 잡음 `vx_std` 0.05 · `wz_std` 0.2. ROS 파라미터 파일은 YAML 앵커를 쓸 수 없어서(rcl이 거부) 사본으로 두었다. FollowPath를 바꾸면 Approach도 같이 바꾼다. `slam_navigation.launch.py`의 `max_speed`, `max_turn`은 Approach에도 상한으로 걸린다.
- **2 cm는 맞출 수 있나**: 드라이버가 속도를 0.01 m/s 단위로 반올림해서 보내므로 0.04 m/s 이하에서는 0, 0.01, …, 0.04만 나간다. 바퀴는 명령 뒤 약 0.1 s(지연 0.07 s, 시정수 0.03 s) 늦게 반응한다. 0.04 m/s로 0.1 s 가면 4 mm이므로 멈추는 정밀도는 충분하다. 문제는 바꾸는 순간의 좌우 오차다. 첫 모의 시험에서는 바꿀 때 옆으로 2–5 cm 비켜 있으면 끝까지 거의 그대로 남아 2 cm를 넘었다. MPPI의 예측 구간(56 × 0.05 = 2.8 s)이 0.04 m/s에서는 11 cm뿐인 것이 원인으로 보이며, 설정을 맞추는 중이다. 측정값은 8절에 적는다.

## 4. 진행 검사 (제자리 회전 포함)

`progress_checker`와 `approach_progress_checker`는 `nav2_controller::PoseProgressChecker`다(2026-12-03 전에는 거리만 보는 SimpleProgressChecker). 기준 자세에서 `required_movement_radius`만큼 움직이거나 `required_movement_angle`만큼 돌면 진행으로 센다. 좁은 곳에서 제자리 회전이 길어져도 실패하지 않는다.

2026-12-02 loop7(4.3에서 말한 사례)을 다시 보면, 로봇은 처음 6 s에 114° 돌고 그 뒤 19 s 동안 서 있었다. MPPI가 앞으로 가는 호(0.07 m/s, 0.35 rad/s)를 계속 냈고, 충돌 감시(FootprintApproach)가 `/cmd_vel`을 0으로 만들었다. 새 검사기로도 이 구간은 실패한다. 처음 6 s의 회전으로 기준 자세만 새로 잡히고, 그 뒤 20 s가 지난 약 26 s에 끝난다. 이 교착은 path_tracker의 막힘 감지(4.3: `/cmd_vel_nav` ≠ 0, `/cmd_vel` = 0이 2 s)가 맡는다.

## 5. RETREAT (`/backup`)

- 목표: `BackUp`의 `target.x` = 0.20(부호 무관, 뒤로 감), `speed` = 0.05, `time_allowance` 예: 10 s.
- `behavior_server.backup.minimum_speed`: 0.10 → 0.02. BackUp은 이 값보다 느린 요청을 이 값으로 올린다. 그래서 0.05 m/s 요청이 0.10 m/s로 달렸다.
- 실물 launch: `slam_navigation.launch.py reverse:=false`는 2026-12-03 전까지 velocity_smoother의 최소 속도를 0으로 두어 `/backup`도 전혀 움직이지 못했다(BackUp → `/cmd_vel_nav` → velocity_smoother). 이제 `retreat_speed`(기본 0.05 m/s)까지의 후진은 통과한다. 컨트롤러(MPPI)는 여전히 후진하지 않는다. `retreat_speed:=0`이면 예전처럼 후진이 모두 막힌다. **mission.yaml `retreat_speed`(0.05)보다 작게 두면 안 된다.**
- 충돌 검사: BackUp은 지역 비용 지도에서 몸 윤곽을 2 s 앞(`simulate_ahead_time`)이나 남은 거리 중 짧은 쪽까지 미리 움직여 본다. 0.05 m/s면 10 cm다. 부딪힐 것 같으면 멈추고 `COLLISION_AHEAD`(714)로 끝난다. LiDAR는 뒤 ±19°(팔 받침)를 못 보므로, 그 안의 장애물은 전에 본 것만 비용 지도에 남아 있다. 실물 시험은 넓은 곳에서 사람이 지켜보며 한다.

## 6. 바닥 물체 (`/floor_objects/obstacles`)

형식은 4.7 그대로다: `sensor_msgs/PointCloud2`, `map` 좌표. 물체는 LiDAR(높이 0.132 m)보다 낮다. 그래서 기존 obstacle layer에 관측원으로 넣으면, 바로 그 층의 LiDAR 빔이 물체 위를 지나가며 표시를 곧바로 지운다. 대신 전역·지역 비용 지도에 **별도 층 `floor_objects_layer`**(`nav2_costmap_2d::ObstacleLayer`)를 두었다.

- 표시: 받은 최신 점구름의 점을 모두 표시한다(`observation_persistence` 0이라 최신 하나만 씀). 부풀림은 다른 장애물과 같다.
- 지우기: 같은 층에서 LiDAR 빔으로 지운다(관측원 `scan_clearing`, 표시는 안 함). 갱신마다 지우기가 표시보다 먼저 일어난다(`ObstacleLayer::updateBounds`). 그래서 목록에 있는 물체는 계속 표시된다. 목록에서 빠진 물체(집었거나 지금 목표가 됨)는 LiDAR 빔이 그 칸 위를 지나가면 지워진다. LiDAR가 못 보는 칸(팔 받침 뒤, 벽 뒤, 3 m 밖)은 볼 때까지 남는다.

target_planner가 지킬 것:
1. **지금 목표인 물체는 빼고** 보낸다. 넣으면 물체와 그 부풀림 때문에 접근 자세(몸 앞 3–10 cm)가 막혀 경로 계획이 실패하거나 MPPI가 다가가지 않는다.
2. 매번 남은 목록 전체를 1–2 Hz로, **현재 시각 stamp**로 다시 보낸다. 구독은 best effort · volatile(SensorDataQoS)이다. 지역 비용 지도(`odom`)는 stamp 시각의 `map → odom`으로 옮기므로, 오래된 stamp는 변환이 어긋나거나 실패한다.
3. 물체 상태가 바뀌면(집음 · 넣음 · 바닥에 내려놓음) 타이머(0.5 s)를 기다리지 않고 **바로 다시 보낸다**(2026-12-04). 집은 직후 후진이 실패하면(K10) 0.1 s 뒤에 바로 그 자리에서 계획한다. 이때 방금 집은 물체의 옛 자리가 남아 있으면, 돌아서는 몸체 뒤쪽이 그 자리에 걸려 접근 방향을 헛되이 다 쓰고 F40이 났다(docs/sm-scenario-random.md 발견 3). 실물 비용 지도에서는 목록에서 빠진 칸도 LiDAR 빔이 지나가야 지워진다. 그래서 몸 바로 앞 칸이 빔에 지워지는지 실물에서 확인해야 한다.
3. **목록이 비어도 빈 점구름**(필드 x, y, z, 점 0개)을 보낸다. 층은 다음 점구름이 올 때까지 마지막 것을 계속 쓴다(오래됨 검사 없음). 보내기를 그냥 멈추면 마지막 물체들이 영영 남는다.
4. 점의 높이는 바닥(z = 0)이면 된다(높이 필터 −0.10–2.0 m).

다른 방법과 비교:

| 방법 | 안 쓴 까닭 |
|---|---|
| 기존 obstacle layer에 관측원 추가(4.1/4.7 문구) | 같은 층의 LiDAR 빔이 낮은 물체를 바로 지움. 그 층에서 LiDAR 지우기를 끄면 사람·상자처럼 움직이는 장애물이 안 지워짐 |
| 별도 층에 표시만(지우기 없음) | 집었거나 목표가 된 물체가 지워지지 않음 |
| 두 번째 정적 층 + `OccupancyGrid` | 형식과 토픽이 바뀜. 지도와 크기·원점을 맞춰야 함 |
| 층별 비우기 서비스(`ClearEntireCostmap`의 `plugins`)로 집은 물체 지우기 | 그 층을 비운 뒤 전체 비용 지도도 비워서, 전역 지도의 벽이 다음 `/map`까지 사라짐(`ClearCostmapService::clearEntirely`). Cartographer는 `/map`을 다시 보내지만 저장 지도(map_server)는 안 보냄 |
| keepout 필터 | 마스크 지도(`OccupancyGrid`)가 필요하고 부풀림이 없음. MPPI는 몸 중심만 검사하므로(`consider_footprint: false`) 물체 옆을 스칠 수 있음 |
| STVL | 설치돼 있지 않음 |

## 7. 경로 계획 (Smac State Lattice)

- **주의(2026-12-03)**: 목표 방향이 지금 방향과 크게 다르면 고리 경로가 나온다(8절). 해결 전까지 실물은 `planner:=navfn`으로 돈다.
- 플러그인: `nav2_smac_planner::SmacPlannerLattice`, id는 `GridBased` 그대로. NavFn은 로봇을 점으로 계획하고 중간 자세의 방향을 모두 0으로 둔다(`navfn_planner.cpp`). 그래서 `/is_path_valid`가 모든 자세를 +x를 향한 몸 윤곽으로 검사했다. Lattice는 실제 방향을 가진 몸 윤곽으로 계획한다.
- 동작 조각: `config/lattice/diff_r030_3cm_16h.json`. 차동 구동, 회전 반경 0.30 m, 3 cm 격자, 16방향, 제자리 회전 포함, 104개([config/lattice/README.md](../turtlebot3_manipulation_bringup/config/lattice/README.md)). **격자는 지도 해상도와 같아야 한다.** 실물 Cartographer 지도와 `maps/maze_*`는 3 cm다. `maps/isaac_room`(5 cm)에서는 `planner:=navfn`을 쓴다.
- 후진 계획 안 함(`allow_reverse_expansion: false`). 목표 방향을 지켜서 도착한다(`goal_heading_mode: DEFAULT`).
- 시간: `max_planning_time` 1.5 s(상태 기계 제한 2 s 안). 시간이 넘으면 `tolerance`(0.25 m) 안의 가장 가까운 경로를 돌려주고, 그런 경로가 없으면 **`NO_VALID_PATH`(208)**로 끝난다(`TIMEOUT` 207이 아님). 1.5 s 가까이 걸린 208은 시간 초과로 본다.
- `/is_path_valid`: footprint를 비워 보내면 비용 지도의 몸 윤곽을 쓴다(planner_server 소스로 확인). 경로의 자세마다 그 자세의 방향으로 검사한다.
- 되돌리기: `slam_navigation.launch.py`, `navigation.launch.py`에 `planner:=navfn`. `auto_slam.launch.py`는 기본이 `navfn`이다. Auto SLAM은 실물에서 NavFn으로 검증했다. explore 목표는 방향이 0(+x)이라, Lattice는 경로마다 +x로 도착하도록 도는 길을 만든다(NavFn은 위치만 계획). Auto SLAM에서 Lattice는 아직 시험하지 않았다.

## 8. 시험 결과

모의 시험대(`tools/dev/nav2_mock_rig.sh`, 드라이버 반올림과 바퀴 지연 흉내), Pi 부하 시험, 실물 순서로 채운다. 2026-12-03에는 모의 시험 일부와 PC 계획 시간까지 쟀다. Pi와 실물은 하지 않았다.

| 항목 | 조건 | 결과 |
|---|---|---|
| APPROACH 도착 오차 | 모의. 빈 미로, NavFn 경로, `nav_mode.py` mission 모드, 0.75 m 구간을 오가며 설정마다 6회 | nav2.yaml 그대로: 성공 1/6. GoalAngleCritic `threshold_to_consider` 0.05로: 3/6. 거기에 `wz_max` 0.4: 3/6. 성공 7회는 거리 1.7–1.9 cm, 모두 목표 1.5–1.8 cm 앞에서 멈춤(검사기가 2 cm 안에 처음 들어온 순간 받음), 방향 0.6° 이하. 실패 11회는 모두 좌우 2.2–8.8 cm가 남은 채 진행 검사(105)로 끝남. 바꿀 때의 좌우 오차가 끝까지 거의 그대로 남음(마지막 설정: +3.0 → +2.3, −5.1 → −4.8, +2.2 → +2.3 cm) |
| APPROACH 도착 오차 | 실물 | 미측정 |
| `/backup` 0.20 m, 0.05 m/s | 모의 / 실물(넓은 곳, 사람이 지켜봄) | 미측정 |
| 바닥 물체 표시·지우기 | 모의, 전역·지역 비용 지도 | 미측정 |
| NavigateToPose(이 저장소의 트리) | 모의, Lattice | 기본 트리(`navigate_to_pose_no_backup.xml`), 0.6 m 앞: 성공 4.6 s. 일반 검사기(0.25 m)라 목표 24 cm 앞에서 끝남. `navigate_to_pose.xml`, 180° 반대 방향 0.31 m 뒤: 80 s 안에 못 감(진행 검사 실패 2회). Lattice가 1.81 m짜리 고리 경로를 냈고, 1 Hz로 다시 계획할 때마다 고리가 바뀜 |
| 계획 시간 Lattice / NavFn | PC(참고), 미로 지도 2장 × 30쌍, 시작·목표 방향 무작위(`pi_plan_bench.sh`) | Lattice: 모두 성공(30/30, 30/30). 중앙값 1.5 ms(빈 미로) / 7.3 ms(상자 5개), 최대 107 / 55 ms. NavFn: 중앙값 0.1 ms, 최대 0.2 ms. 같은 쌍에서 Lattice 경로가 NavFn보다 1.5배 넘게 긴 경우가 지도마다 5/30(최대 3.0배): 고리 경로 |
| 계획 시간 Lattice / NavFn | Pi, 같은 조건 | 미측정 |
| MPPI 주기·CPU, FollowPath / Approach | Pi(`pi_nav2_load.sh`) | 미측정 |

**Lattice 고리 경로(2026-12-03 모의에서 발견, 미해결).** 목표 방향이 지금 방향과 크게 다르면 제자리에서 돌지 않고 반경 0.30 m 호로 크게 도는 고리를 낸다. 가설: (1) 목표 근처에서 붙이는 해석적 확장(Dubins 곡선, 제자리 회전 없음)이 `analytic_expansion_max_length`(3.0 m)보다 짧으면 곧바로 채택된다. (2) 제자리 회전 벌점 `rotation_penalty` 5.0은 22.5°마다 직진 15 cm에 해당하고, 180° 회전은 직진 1.2 m만큼 비싸다. 다음에 할 일은 두 값을 낮춰 경로 모양과 계획 시간을 비교하는 것이다. Smac은 `analytic_expansion_max_length`를 회전 반경의 4–5배보다 작게 두면 계획 시간이 늘 수 있다고 적고 있다. 해결 전까지 실물 주행은 `planner:=navfn`으로 한다.

## 9. 상태 기계 쪽에 필요한 변경

이 브랜치에서는 `logicat_mission/`, `logicat_interfaces/`, `docs/state-machine-design.md`를 고치지 않는다. 아래는 그쪽에서 정할 것이다.

1. 4.7 표 "Nav2 쪽 현재 상태" 열: APPROACH 세 이름이 생겼다. `backup.minimum_speed`는 0.02다. 바닥 물체는 별도 층으로 들어갔다.
2. 4.1, 4.7의 "obstacle layer 관측원으로 추가(표시만, 지우기 없음)"는 실제와 다르다. 실제는 별도 층 `floor_objects_layer`이고, 표시는 점구름으로만, 지우기는 LiDAR 빔으로 한다. 토픽·형식은 같다.
3. target_planner: 6절의 1–3(지금 목표 빼기, 1–2 Hz 현재 stamp, 빈 목록이면 빈 점구름).
4. path_tracker: 바꾸는 조건은 `min(남은 경로, 직선 거리) ≤ approach_distance`로 한다. NORMAL이 먼저 성공해도 APPROACH를 보낸다. 세 id는 늘 모두 채운다.
5. path_planner: 4.2 "계획 시간 제한 1 s"와 9.4 `plan.timeout` 2 s가 다르다(Nav2는 1.5 s로 맞춤). 경로 끝이 목표와 같은지 확인한다. 1.5 s 가까이 걸린 `NO_VALID_PATH`는 시간 초과다. 4.2 "NavFn, … 바꿀 예정"은 바뀌었다.
6. 실물 실행: RETREAT에는 `slam_navigation.launch.py`의 `retreat_speed` ≥ mission.yaml `retreat_speed`(둘 다 기본 0.05)가 필요하다.

## 10. 남은 일

- Lattice 고리 경로 해결(8절): `rotation_penalty`, `analytic_expansion_max_length`를 낮춰 경로 모양과 계획 시간을 비교한다.
- APPROACH 설정 확정: 모의 시험으로 `Approach` 값을 맞춘다. 안 되면 다른 컨트롤러(Graceful 등)를 제안한다.
- Pi: 계획 시간(`pi_plan_bench.sh`), APPROACH의 MPPI 20 Hz·CPU(`pi_nav2_load.sh MODE=approach`).
- 실물: APPROACH 도착 오차, `/backup` 거리와 속도(넓은 곳, 사람이 지켜봄), 녹화 `RECORD_KIND=nav_real`.
- 몸 윤곽 실측: 지금 x −0.210–+0.100 m, y ±0.158 m(손목 D435 단 상태). 줄자로 확인한다.
