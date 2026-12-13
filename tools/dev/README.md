# 개발·검증 도구

실행은 저장소 루트에서 `source install/setup.bash` 뒤에 합니다. 시뮬레이션 도구는 Isaac 쪽 ROS 도메인(예: `ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)에서 씁니다. 실물 도구는 로봇 도메인 `ROS_DOMAIN_ID=<로봇 도메인>`(우리 로봇: 31)에서 쓰고, 정적 피어도 지정합니다. 아래 표의 31·`windforce08-rbp4`·`192.168.50.10`·`~/LogiCat`은 우리 로봇 기본값입니다. 다른 로봇은 자기 값으로 바꿉니다.
- PC: `ROS_STATIC_PEERS=$(getent hosts <Pi 호스트>.local | awk '{print $1}')`(우리 로봇: `windforce08-rbp4`). 학원 Wi-Fi에서는 Pi 주소가 재부팅하면 바뀔 수 있습니다. 우리 로봇은 2026-12-12부터 전용망(ROBOT_LAN)이라 Pi 192.168.50.100, PC 192.168.50.10으로 고정입니다.
- PC: `FASTDDS_DEFAULT_PROFILES_FILE=<저장소>/src/tools/dev/fastdds_peers.xml`. 정적 피어의 탐색 범위를 참가자 4개에서 20개로 넓힙니다. 없으면 나중에 뜬 PC 노드(예: Cartographer)를 Pi가 못 찾을 수 있습니다(2026-12-02).
- Pi: `ROS_STATIC_PEERS=<PC 주소>`

Pi에서 쓰는 도구 5개(`real_explore_watch.py`, `real_estop.sh`, `nav_step.py`, `scan_sectors.py`, `pi_nav2_load.sh`)는 Pi의 `~/LogiCat/src/tools/dev/`에도 같은 파일로 있습니다(2026-12-02 체크섬 확인).

## 시뮬레이션 (Isaac, `/isaac/ground_truth/pose` 사용)

| 파일 | 용도 |
|---|---|
| `run_p3_profile.sh OUTDIR TAG [auto_slam 인자]` | 공통 맵에서 창 없이 Auto SLAM 한 번: Isaac·컨트롤러·auto_slam·기록기를 띄우고, 끝나면 지도 저장과 프로세스 정리까지 |
| `explore_monitor.py OUT.json [제한 s] [멈춤 판정 s]` | 탐색 진행(30 s마다), `explore/status`, 실제 경로 길이, 멈춤 감지. 끝에 map→world 변환 저장 |
| `eval_p3.py MAP.yaml TF.json common_map.usda` | 저장 지도를 공통 맵 정답(벽 W1~W10, 수거함, 받침대)과 비교 |
| `bestfit.py MAP.yaml TF.json common_map.usda` | 지도를 정답에 최적 정렬한 뒤 `eval_p3.py` 실행(끝 시점 SLAM 자세 오차와 지도 자체 오차를 분리) |
| `state_logger.py OUT.csv` | 정답 자세, 차체 높이·기울기, 바퀴·팔 속도, `/cmd_vel`을 20 Hz로 기록 |
| `cmd_logger.py OUT.csv` | `/cmd_vel` 기록(속도 상한·후진 여부 확인) |
| `check_2a.py` | 4×4 m 연습용 방에서 1 m 직진·360° 회전 odom 대 정답, 스캔 대 방 형상, 카메라 주기 |
| `check_drive_arm.py [--sim]` | 직진 거리(odom·정면 스캔), 팔·그리퍼 목표 도달 (mock·Isaac 공용) |
| `nav_goal.py X Y YAW_DEG` | 정답 좌표계 목표 하나를 실시간 Cartographer 지도 좌표로 바꿔 Nav2에 보내고 실제 도착 오차 보고 |
| `com.py URDF` | URDF 질량 정보로 팔 자세별 전체 무게중심 계산 |

## 실물 (Pi 또는 PC)

| 파일 | 용도 |
|---|---|
| `opencr_read_joints.py` | OpenCR(ID 200)에서 팔·그리퍼 현재 위치 읽기. **읽기 명령만**, bringup이 꺼져 있을 때 Pi에서 `ssh ... 'python3 -' < 파일` |
| `opencr_read_info.py` | PING(모델·펌웨어 버전), 토크 상태, 목표·현재 위치 읽기. 읽기만 |
| `opencr_timing.py` | 패킷 종류별 왕복 시간 측정. **쓰기 포함**(하트비트, 바퀴 0, 팔·그리퍼 목표 = 현재 위치라 움직이지 않음) |
| `scan_sectors.py` | 방향별(앞·좌·우·뒤 8구역) 가장 가까운 LiDAR 점과 scan 프레임 TF. 읽기만. 한쪽에 물체를 두고 LiDAR 좌우 방향 확인: Pi에서 `python3 ~/LogiCat/src/tools/dev/scan_sectors.py` |
| `hw_drive_test.py` | 바퀴를 띄운 상태에서 전진·후진·좌우 회전 각 3 s(시간 제한 있음). 바닥에서는 쓰지 않음 |
| `speed_sweep.py --lifted OUT.csv [--hold 3] [--rest 1.5] [--quick \| --rounding]` | **바퀴를 띄운 상태 전용**(Pi, bringup 켜고 Nav2 끔). 전진 0.01~0.26 m/s, 후진 −0.01~−0.20, 좌우 회전 0.025~1.82 rad/s를 HOLD초씩 단계로 주고 odom을 기록. 전체 43단계 약 3분 15초, `--quick` 19단계. `--rounding`은 반 단위에서 먼 12단계(0.018, 0.078 m/s 등, 약 1분)로, 드라이버가 0.01 단위를 버리는지 반올림하는지 구분함. `--lifted` 없거나 `/cmd_vel`을 보내는 다른 노드가 있으면 시작 안 함. odom이 1 s 끊기면 멈추고, 끝나거나 Ctrl+C면 속도 0을 보냄 |
| `speed_fit.py SWEEP.csv [OUT.png] [--driver round\|trunc]` | PC. odom 위치를 미분한 속도로 단계마다 정상 상태 속도와 1차 + 지연 응답(이득, 시정수, 지연)을 맞추고, 직진·후진·좌회전·우회전별로 명령 대비 실제 속도 직선을 구함. 예측값(`pred`)도 함께 냄: 드라이버가 OpenCR에 보내는 값(0.01 단위. 기본 `round`는 2026-12-02 저녁 이후 드라이버, `trunc`는 그 전 녹화용: `speed_sweep_20261202.csv`는 `--driver trunc`로 그때 표가 그대로 나옴)을 모터 속도 단위(0.229 rpm = 0.79 mm/s)로 다시 내린 값. 그림은 실제/명령 비율과 예측선, 0~0.5 s 단계 응답. 합성 데이터로 이득, 시정수, 지연을 되찾는 것을 확인했고, 2026-12-02 실물 결과는 `simulation/records/2026-12-02/speed_sweep/`(버림 드라이버), 반올림 확인은 `.../optimization/` |
| `map_geometry.py A.yaml [B.yaml ...] [--names a,b] [--out fig.png]` | PC. 정답 없이 저장 지도의 기하를 잼: 바깥 벽 네 개의 직선, 벽 두께(이중 벽이면 커짐), 휨, 모서리 각도, 바깥 크기, 칸막이 위치. 두 번째 지도부터는 첫 지도에 정렬(90° 후보 + ICP)해서 벽 칸 사이 거리를 냄(반복성). 직사각형 바깥 벽이 있는 실물 미로용 |
| `path_on_map.py BAG MAP.yaml OUT.png [--since EPOCH] [--carto-start EPOCH] [--mark EPOCH:글자]` | PC. 녹화의 `/odom`을 `map → odom`으로 옮겨 지도 위에 주행 경로를 그림. 녹화에 `map → odom`이 없으면 Cartographer 시작 시각의 자세를 지도 원점으로 씀. 경로 길이는 odom으로 셈 |
| `obstacle_stop_eval.py BAG [--out fig.png] [--at EPOCH ...]` | PC. 주행 녹화에서 앞에 갑자기 나타난 장애물을 찾고(몸 앞 여유가 한 스캔에 10 cm 이상 줄어듦), 명령 단계별(MPPI, 평활, 충돌 감시 뒤) 0이 된 시각, odom 정지 시각, 정지 중 이동 거리, 정지 시 여유, 충돌 감시 동작을 냄. |
| `odom_vs_slam.py BAG [BAG ...] [--since EPOCH] [--until EPOCH]` | PC. 녹화에서 바퀴 odom과 Cartographer 자세를 비교. 제자리 회전 구간(4 s 이상)은 회전각 비율과 회전 중심(로봇 기준 위치), 직진 구간(2 s 이상)은 거리 비율과 옆으로 치우친 각도. 바퀴 간격·반지름, LiDAR 장착 위치·방향 보정이 필요한지 보는 용도. 2026-12-02 결과는 `simulation/records/2026-12-02/analysis/odom_vs_slam_20261202.txt` |
| `fastdds_peers.xml` | PC 노드용 Fast DDS 설정. 정적 피어 탐색 범위를 참가자 4개 → 20개로(`FASTDDS_DEFAULT_PROFILES_FILE`) |
| `net_multicast_test.py recv\|send <자기 주소> [초]` | PC·Pi. 지정한 인터페이스 주소로 UDP 멀티캐스트(225.0.0.1:49150) 5개를 주고받음. `ros2 multicast`는 인터페이스를 못 골라, Wi-Fi가 기본 경로인 PC에서는 전용망이 멀쩡해도 실패함. |
| `net_pingpong.py pong` / `ping HZ 크기 개수` | Pi에서 pong, PC에서 ping. ROS 2 왕복 시간(PC 시계로만 재므로 두 시계가 달라도 됨)과 수신 개수. 2026-12-12 전용망 결과: 64 B 20 Hz 중앙 6.5 ms, 50 KB 10 Hz 중앙 27.5 ms |

### 실물 Auto SLAM

| 파일 | 어디서 | 용도 |
|---|---|---|
| `pi_nav2_load.sh` | Pi, bringup 끔 | 실물과 분리한 도메인(77, localhost)에서 실물 Nav2 설정을 빈 지도로 띄우고 목표 하나를 줌. MPPI 주기와 CPU만 봄. 하드웨어를 구독하지 않아 아무것도 움직이지 않음. `ssh ... 'bash -s' < pi_nav2_load.sh`. `MODE=approach`면 트리의 선택 토픽으로 APPROACH 모드(Approach 컨트롤러, 정밀 검사기)를 골라 따라감: `ssh ... 'MODE=approach bash -s' < pi_nav2_load.sh`. 끝에 나오는 최대 전진 명령(FollowPath는 0.10, Approach는 0.04 m/s 이하)으로 어느 컨트롤러가 돌았는지 확인 |
| `nav_step.py DIST [TIMEOUT_S]` | Pi, Nav2 실행 중 | **로봇이 움직임.** 현재 방향으로 DIST m 앞에 Nav2 목표 하나. 앞 LiDAR 여유가 DIST + 0.15 m보다 짧으면 시작 안 함. 시간이 넘거나 Ctrl+C면 목표 취소. 결과를 odom과 LiDAR 앞뒤 거리로 보고. 도착 허용 반경이 0.25 m라서 0.6 m 이상으로 시험 |
| `nav_loop.py X1,Y1 X2,Y2 ... [--laps 3] [--first N] [--home X,Y,YAW_DEG \| start] [--timeout 60] [--csv OUT]` | Pi, Nav2 실행 중 | **로봇이 움직임.** 지도 좌표 경유점을 차례로 NavigateToPose 목표로 보내 여러 바퀴 돎(장애물 우회 시험). 목표 방향은 들어오는 방향, 목표마다 항상 경로를 새로 계산하는 트리(`navigate_to_pose_no_backup_replan.xml`) 요청. 구간 제한 시간, 연속 실패·배터리 저전압이면 멈춤, Ctrl+C면 목표 취소. error 102와 "성공인데 목표에서 멂"은 한 번 다시 보냄. `--home`은 시작 전과 끝에 그 자세로(위치 → 제자리 방향 맞추기, 허용 0.10 m·0.10 rad). 지도 위치를 10 Hz로 CSV에 씀. |
| `frontier_check.py OUT.png [--min-size 0.35] [--potential 20] [--gain 1]` | PC, 실물 도메인 | 읽기만. explore_lite(326cf8a)와 같은 방법으로 지금 코스트맵의 탐색 경계를 계산해 그림으로 저장(빨강: 남는 경계, 주황: 크기 미달). 탐색을 시작하기 전에 첫 목표를 미리 봄. `--potential`은 `explore.yaml`의 `potential_scale`에 맞춤(3 cm 지도에서 33.3) |
| `record_slam_bag.sh [NAME [토픽 ...]]` | PC, bringup 뒤 | 도메인·피어는 `ROS_DOMAIN_ID`·`ROS_STATIC_PEERS`를 따르고, 없으면 우리 로봇 기본값(31, `windforce08-rbp4.local`). `/scan /odom /tf /tf_static /battery_state`(+ 뒤에 적은 토픽)를 `simulation/records/<날짜>/<RECORD_KIND, 기본 autoslam_real>/bags/NAME`(mcap)에 녹화. 주행 시험은 `RECORD_KIND=nav_real`에 `/cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /plan /goal_pose`를 더함. 시작 전에 `/scan`·`/odom` 수신 확인, 같은 이름이 있으면 거부. Ctrl+C로 끝냄. 1 cm 후처리용 원본(`cartographer_rosbag_validate`가 읽는 것 확인). 분당 약 3 MB |
| `real_explore_watch.py START DURATION [INTERVAL] [STALL]` | Pi, 탐색 중 | 읽기만. INTERVAL초(기본 30)마다 한 줄: explore 상태, odom 위치·누적 거리, 몸 밖 최근접 점, 배터리 전압(최근 10초 중앙값), Nav2 목표·교체(`repl`)·성공·실패·복구, 충돌 감시 동작, 제어 주기 미달, TF 오류, CPU·온도. 다음 경우에 끝남: 탐색 완료, explore 종료, STALL초(기본 90) 동안 odom 5 cm 미만 이동, 배터리 `--low-v`(11.0 V) 미만. `--warn-v`(11.2 V) 미만이면 경고. 두 전압은 방전 곡선을 재기 전의 임시값. 이벤트는 `--nav2-log`, `--explore-log`(기본 `~/nav2_YYYYMMDD.log`, `~/explore_YYYYMMDD.log`)에서 START 이후만 셈 |
| `real_estop.sh` | Pi | explore_lite SIGINT + Nav2 목표(navigate_to_pose·navigate_through_poses·follow_path·backup·spin·drive_on_heading) 모두 취소. 그러면 속도가 0으로 줄고, 마지막 명령 0.5 s 뒤 diff_drive가 멈춤. bringup·Nav2·Cartographer는 그대로 둠. 도메인·PC 주소·작업 공간은 `LOGICAT_DOMAIN`·`PC_IP`·`LOGICAT_WS`(기본값은 우리 로봇: 31, 10.2.150.180, `~/LogiCat`). 미션 중이면 PC에서 먼저 `/estop`(대시보드 비상 정지)을 씁니다 |

`real_explore_watch.py`의 `repl`은 explore가 진행 중인 목표를 새 목표로 바꾼 횟수입니다. Nav2(Lyrical)는 이때마다 "NavigatorMutex: Major error!"를 찍지만, 같은 종류의 이동 명령끼리 목표를 바꾸는 정상 동작이라 무시해도 됩니다(`nav2_core/behavior_tree_navigator.hpp`의 `startNavigating`). 2026-12-01 탐색 1~3에서 13번, 10번, 3번이었습니다.

실물을 움직이는 스크립트는 반드시 시간 제한과 LiDAR 검사를 넣고, Wi-Fi 지연을 피하려면 Pi에서 실행합니다. `ros2 run turtlebot3_manipulation_bringup robot_diagnostics`는 주행 명령 없이 LiDAR 여유와 `/odom` 시각 차이를 확인합니다.

## Nav2 주행 모드 시험 (2026-12-03)

상태 기계 없이 주행 모드 NORMAL·APPROACH·RETREAT(`docs/nav2-drive-modes.md`)를 하나씩 시험합니다. 모드 id는 `logicat_mission/config/mission.yaml`과 같습니다. 실물에 앞서 PC 모의 시험대와 Pi 부하 시험으로 확인합니다.

| 파일 | 어디서 | 용도 |
|---|---|---|
| `nav2_mock_rig.sh [MAP.yaml] [X Y YAW_DEG]` | PC | 로봇 없이 실물 Nav2 설정(`slam_navigation.launch.py`, Cartographer 없음)을 저장 지도에서 돌리는 모의 시험대. Nav2 loopback simulator가 로봇과 Cartographer 대신 TF(map→odom→base_footprint)와 지도에서 만든 스캔(뒤 ±19° 빈칸 포함)을 냄. 도메인 96(`RIG_DOMAIN`), localhost만. 그 도메인에 노드가 이미 있으면 시작 안 함(97은 상태 기계 모의 시험이 씀. 2026-12-03에 둘이 같은 도메인에서 섞였음). `DURATION=초`면 스스로 끝나고 Ctrl+C면 모두 정리. `NAV_ARGS`로 launch 인자를 바꿈(기본은 실물 설정 `max_speed:=0.08 max_turn:=0.4 reverse:=false backup:=false`) |
| `drive_emulator.py [--ideal]` | PC(시험대가 띄움) | `/cmd_vel`을 실물 바퀴처럼 바꿔 시뮬레이터로 넘김: 드라이버의 0.01 단위 반올림, 지연 0.07 s, 1차 지연 0.03 s(2026-12-02 실측), 명령이 0.5 s 없으면 0. 시험대에 `IDEAL=1`을 주면 그대로 넘김 |
| `nav_mode.py ahead D \| to X Y YAW_DEG \| backup D SPEED \| plan X Y YAW_DEG [--mode normal\|approach\|mission]` | Pi(실물) 또는 PC(시험대) | **실물에서는 로봇이 움직임.** `/compute_path_to_pose`(GridBased)로 경로를 만들고, 모드 id(컨트롤러, 목표 검사기, 진행 검사기)를 넣은 FollowPath로 보냄. `mission`(기본)은 남은 경로나 직선 거리가 `--switch`(0.30 m) 이하가 되면 같은 경로로 APPROACH 목표를 다시 보냄(path_tracker가 할 일과 같음). 멈추고 1.5 s 뒤 map→base_link로 도착 오차를 잼: 거리, 목표 방향 기준 앞뒤·좌우, 방향. `backup`은 `/backup`을 D m, SPEED m/s로 보내고 odom 거리와 순항 속도를 잼. 시작 전에 앞(또는 뒤) LiDAR 차선을 검사하고, 시간 제한이 넘거나 몸 밖 점이 `--stop-margin`(0.02 m) 안으로 들어오거나 Ctrl+C면 목표를 취소함. 뒤 ±19°는 LiDAR가 못 보므로 `backup`은 사람이 지켜봄. `plan`은 계획만(움직이지 않음). `--csv`로 한 번에 한 줄 기록 |
| `floor_objects_check.py X1,Y1 [X2,Y2 ...] [--drop 1]` | PC(시험대) 또는 실물 도메인 | 움직이지 않음. 가짜 `/floor_objects/obstacles`(PointCloud2, `map`)를 내고, 전역·지역 코스트맵에서 물체 자리와 옆(`--probe`)의 비용을 읽음. 이어서 앞의 N개를 목록에서 빼고(집은 물체) 다시 읽어, 뺀 물체는 LiDAR 빔이 지나가면 지워지고 나머지는 남는지 봄. 미션 중에는 쓰지 않음 |
| `plan_bench.py MAP.yaml [--pairs 30] [--limit 2.0] [--csv OUT]` | Nav2 실행 중(시험대, `pi_plan_bench.sh`) | 움직이지 않음. 지도에서 고정 seed로 시작·목표 쌍을 만듦(벽·미탐색에서 0.30 m 이상, 서로 0.8 m 이상, 방향 무작위). 각 쌍으로 `/compute_path_to_pose`(`use_start` true)를 부르고 계획 시간(planner_server가 잰 값), 왕복 시간, 경로 길이를 냄. 끝에 중앙값·90 %·최대와 `--limit`(상태 기계 제한 2 s) 초과 수를 냄. 첫 계획은 준비용이라 세지 않음 |
| `pi_plan_bench.sh` | Pi(bringup 켜져 있어도 됨) 또는 PC | 실물과 분리한 도메인 77(localhost)에서 map_server(미로 지도), 정적 TF, 실물 Nav2 설정을 띄우고 `plan_bench.py`를 Smac State Lattice와 NavFn(`planner:=navfn`)으로 차례로 돌림. 아무것도 움직이지 않음. Pi: `ssh -t ... '~/LogiCat/src/tools/dev/pi_plan_bench.sh'`. `PLANNERS`, `MAPS`, `PAIRS`로 범위를 바꿈. 한 줄씩 결과는 `/tmp/logicat_planbench/plan_bench.csv` |

모의 시험대 예(작업 공간 루트에서). 빈 미로에서는 x 0.5 m, y 0.15~1.2 m 통로가 벽에서 0.45 m 이상 떨어져 있습니다.

```bash
src/tools/dev/nav2_mock_rig.sh src/maps/maze_empty_20261202.yaml 0.5 0.3 90
# 다른 터미널
source src/tools/lyrical_env.bash
export ROS_DOMAIN_ID=96 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST; unset ROS_STATIC_PEERS FASTDDS_DEFAULT_PROFILES_FILE
python3 src/tools/dev/nav_mode.py ahead 0.6 --mode mission --csv /tmp/mock_drive.csv
python3 src/tools/dev/nav_mode.py backup 0.20 0.05
python3 src/tools/dev/floor_objects_check.py 0.5,0.9 0.3,0.6 --drop 1
```

실물 주행 시험은 bringup·Cartographer·Nav2를 띄운 뒤 PC에서 `RECORD_KIND=nav_real tools/dev/record_slam_bag.sh 이름`으로 녹화하면서 Pi에서 `nav_mode.py`를 돌립니다. 로봇을 움직이는 명령은 매번 확인을 받고 실행합니다.

## 상태기계 시험 대시보드 (2026-12-08)

실물(또는 가짜 세계)에서 상태기계를 시험할 때 브라우저로 보는 화면입니다. `mission_dashboard.py`(rclpy 노드 1개, 표준 라이브러리 HTTP 서버)가 `mission_dashboard.html`을 `127.0.0.1`에서만 엽니다. rosbridge·foxglove·새 패키지 설치는 필요 없고 외부 CDN도 쓰지 않습니다(오프라인 동작). 미션(`mission_node` 또는 `real.launch.py`)과 **같은 ROS 도메인**의 PC 터미널에서 띄웁니다.

```bash
# 작업 공간 루트에서
source src/tools/lyrical_env.bash            # ROS + install
export ROS_DOMAIN_ID=<로봇 도메인>            # 실물이면 위 머리말의 정적 피어 설정도 같이
python3 src/tools/dev/mission_dashboard.py --expect-domain <로봇 도메인>
# 브라우저: http://127.0.0.1:8765/
```

| 인자 | 기본 | 뜻 |
|---|---|---|
| `--port N` | 8765 | 주소의 포트. 이미 쓰이면 다른 번호로 |
| `--log-dir DIR` | 작업 공간 루트(`src/`의 부모) | 기록 파일 `mission_events_<날짜>_<시각>.jsonl`을 둘 곳. 저장소(`src/`) 안은 거부 |
| `--append FILE` | – | 그 jsonl에 이어서 씀. 대시보드를 다시 띄워도 지나간 전이 체크가 이어짐(화면에 ↺ 표시) |
| `--expect-domain N` | – | `ROS_DOMAIN_ID`가 N이 아니면 화면 맨 위에 빨간 경고 |
| `--read-only` | – | 버튼을 끔(보기만, 비상 정지는 남음). 서비스는 터미널에서 부름 |
| `--estop-topic T` | `/estop` | 비상 정지 버튼이 발행할 토픽 |

화면
- 맨 위(항상 보임): 연결 상태, `ROS_DOMAIN_ID`, 상위·하위 상태, 두 정지 버튼.
  - **비상 정지**(빨간 큰 버튼): 확인 창 없이 바로 `/estop`(std_msgs/Empty)을 3번 발행합니다. hardware_state_machine이 H07 FAULT로 가서 모든 액션 목표를 취소하고 바퀴 컨트롤러를 끕니다. `/hw/reset`을 부를 때까지 유지되므로, 풀기는 "고장·비상 정지 풀기(`/hw/reset`)" 버튼입니다. `--read-only`여도 켜져 있습니다. 토픽 이름은 `--estop-topic`(기본 `/estop`, mission.yaml `estop_topic`).
  - **미션 정지**(`/hw/stop`): RUN → IDLE(H3), 미션은 요청을 모두 취소하고 차체를 세웁니다(G1). 바퀴 컨트롤러는 켜 둡니다. 다시 시작은 `/hw/start`.
  - PC나 대시보드가 안 되면 Pi에서 `real_estop.sh`를 씁니다.
- 상위 상태기계(`/hw/state`): IDLE·RUN·FAULT, 활성 fault 코드(H01–H07, 한글 뜻), 경고, 배터리(10 s 중앙값), **시작(`/hw/start`)**·**고장·비상 정지 풀기(`/hw/reset`)** 버튼, H1–H7 지나간 횟수. 하드웨어 감시(H1–H7 점검, `real.launch.py hardware_only:=true`)도 이 화면으로 합니다. **준비 안 됨**: 한 번도 못 받은 항목(토픽 아직 없음, `map → odom` 없음 등)이라 시작(IDLE)이나 리셋(FAULT)을 막고 있는 것. 고장은 아니고, 다 사라져야 H1·H6이 됩니다.
- 하위 상태기계(`/mission/state`): 상태, 단계(phase), 작업, 대상, 시도 횟수, 주행 모드, 물체 수(찾음·놓음·목표), 마지막 fault와 복구 가능 여부, 상태 줄, **미션 초기화(`/mission/reset`)** 버튼.
- 상태기계 그림: 지금 상태를 강조하고, 실제로 지나간 전이만 선과 횟수로 그립니다. 선에 마우스를 올리면 행 ID별 횟수가 나옵니다. 파란 굵은 선은 마지막 전이입니다.
- 가짜 세계 미검증 경로: 가짜 세계 회귀(2026-12-07, 14번)에서 한 번도 안 나온 경로(S17, L10, L11, 곧게 이동 후 재계획, 곧게 접근, 도착 뒤 목표 이동, 목표 회전 원 경고, 그 뒤 main #19로 생긴 들어온 길로 후진)가 실물에서 나왔는지. 목록은 `mission_dashboard.py`의 `KEY_ROWS`와 `BEHAVIOURS`(`key_path`, 이벤트 종류는 `BEHAVIOUR_BY_KEY`)입니다.
- 전이 행 체크: 코드에 있는 행(G·W·S·P·K·C·L·R·E·X, H1–H7)마다 지나간 횟수. 마우스를 올리면 설계 문서의 행 설명, 누르면 아래 기록을 그 행으로 거릅니다.
- 전이 기록: `/mission/events` 시간순 표(위가 최신)와 동작 로그·거부·버튼 호출. 종류·글자로 거를 수 있습니다.
- 연결: 토픽마다 마지막 수신 뒤 지난 시간과 발행자 수, 서비스 유무, 환경 변수, 기록 파일 위치.

행 ID를 읽는 법
- 하위: 미션 이벤트의 이유가 `S17: ...`처럼 행 ID로 시작합니다(planning_master).
- 상위: 이벤트 이유도 `H1: /hw/start`, `H4: monitor: ...`처럼 행 ID로 시작합니다(hardware_state_machine, 2026-12-09부터). 거부(H2·H7)도 이벤트로 나오고, 상태가 그대로라 `from`과 `to`가 같습니다(`IDLE → IDLE`, `FAULT → FAULT`).
- 행이 없는 동작(곧게 이동·곧게 접근·목표 이동 등)도 미션 이벤트로 나옵니다. 이유가 `act/<종류>: <설명>`(예: `act/straight_replan: ...`)이고 상태는 그대로(`from == to`)라 전이로 세지 않습니다. 종류는 `planning_master.cpp`의 `report_action` 호출에 있습니다.
- 예전 로그와 예전 빌드: 이유에 행 ID가 없으면 이유 글과 fault 코드로 H 행을 정하고, 거부·동작은 `/rosout` 문구로 셉니다. 같은 일이 이벤트와 `/rosout`에 둘 다 오면 5 s 안의 같은 글은 한 번만 셉니다.
- 행 목록은 `logicat_mission` 코드에서, 행 설명은 `docs/state-machine-design.md` 9절과 `docs/mission-flow.md` 표에서 띄울 때 읽습니다.

기록 파일(jsonl, 한 줄에 하나): `kind`가 `event`(전이: `machine`, `from`, `to`, `row`, `reason`, `fault`, `state_line`, `stamp`), `refused`(H2·H7), `behaviour`(행 없는 동작: `act/` 이벤트, 예전 빌드는 동작 로그), `call`(버튼: `service`, `success`, `message`. 비상 정지는 `service`가 `/estop`), `start`·`stop`(대시보드 켬·끔)입니다. 모든 줄에 PC 시각 `wall`이 있습니다.

주의
- **시작(`/hw/start`)을 누르면 로봇이 바로 움직입니다**(바퀴·팔). 비상 정지 말고는 버튼마다 확인 창이 뜹니다.
- 다른 PC에서 보려면 그 PC에서 `ssh -L 8765:127.0.0.1:8765 <대시보드 PC>`로 터널을 열고 그 PC의 브라우저로 엽니다. 서버는 `127.0.0.1` 밖으로 열지 않습니다.
- 대시보드를 끄거나 브라우저를 닫아도 미션에는 영향이 없습니다. 대시보드는 `/hw/*`·`/mission/reset`을 부를 때만 미션에 닿습니다.
- 가짜 세계로 연습: `ROS_DOMAIN_ID=<빈 도메인> python3 src/logicat_mission/test/mission_flow_world.py --scenario p3_random --seed 7 --hold`를 띄우고, 같은 도메인과 `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`로 대시보드를 띄웁니다. 띄우기 전에 그 도메인을 다른 프로세스가 쓰는지 확인합니다.
