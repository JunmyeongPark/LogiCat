# 개발·검증 도구

실행은 저장소 루트에서 `source install/setup.bash` 뒤에 합니다. 시뮬레이션 도구는 Isaac 쪽 ROS 도메인(예: `ROS_DOMAIN_ID=89 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`)에서 씁니다. 실물 도구는 `ROS_DOMAIN_ID=31`에서 쓰고, 정적 피어도 지정합니다.
- PC: `ROS_STATIC_PEERS=$(getent hosts windforce08-rbp4.local | awk '{print $1}')`. Pi 주소는 재부팅하면 바뀔 수 있습니다.
- PC: `FASTDDS_DEFAULT_PROFILES_FILE=<저장소>/src/tools/dev/fastdds_peers.xml`. 정적 피어의 탐색 범위를 참가자 4개에서 20개로 넓힙니다. 없으면 나중에 뜬 PC 노드(예: Cartographer)를 Pi가 못 찾을 수 있습니다(2026-12-02).
- Pi: `ROS_STATIC_PEERS=<PC 주소>`

Pi에서 쓰는 도구 5개(`real_explore_watch.py`, `real_estop.sh`, `nav_step.py`, `scan_sectors.py`, `pi_nav2_load.sh`)는 Pi의 `~/LogiCat/src/tools/dev/`에도 같은 파일로 있습니다(2026-12-02 체크섬 확인). 실물 실행 절차는 [자율주행 실행 가이드](../../../docs/자율주행_실행가이드.md)에 있습니다.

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
| `obstacle_stop_eval.py BAG [--out fig.png] [--at EPOCH ...]` | PC. 주행 녹화에서 앞에 갑자기 나타난 장애물을 찾고(몸 앞 여유가 한 스캔에 10 cm 이상 줄어듦), 명령 단계별(MPPI, 평활, 충돌 감시 뒤) 0이 된 시각, odom 정지 시각, 정지 중 이동 거리, 정지 시 여유, 충돌 감시 동작을 냄. 시험 계획: [docs/시험계획_자율주행_장애물.md](../../../docs/시험계획_자율주행_장애물.md) |
| `odom_vs_slam.py BAG [BAG ...] [--since EPOCH] [--until EPOCH]` | PC. 녹화에서 바퀴 odom과 Cartographer 자세를 비교. 제자리 회전 구간(4 s 이상)은 회전각 비율과 회전 중심(로봇 기준 위치), 직진 구간(2 s 이상)은 거리 비율과 옆으로 치우친 각도. 바퀴 간격·반지름, LiDAR 장착 위치·방향 보정이 필요한지 보는 용도. 2026-12-02 결과는 `simulation/records/2026-12-02/analysis/odom_vs_slam_20261202.txt` |
| `fastdds_peers.xml` | PC 노드용 Fast DDS 설정. 정적 피어 탐색 범위를 참가자 4개 → 20개로(`FASTDDS_DEFAULT_PROFILES_FILE`) |

### 실물 Auto SLAM

| 파일 | 어디서 | 용도 |
|---|---|---|
| `pi_nav2_load.sh` | Pi, bringup 끔 | 실물과 분리한 도메인(77, localhost)에서 실물 Nav2 설정을 빈 지도로 띄우고 목표 하나를 줌. MPPI 주기와 CPU만 봄. 하드웨어를 구독하지 않아 아무것도 움직이지 않음. `ssh ... 'bash -s' < pi_nav2_load.sh` |
| `nav_step.py DIST [TIMEOUT_S]` | Pi, Nav2 실행 중 | **로봇이 움직임.** 현재 방향으로 DIST m 앞에 Nav2 목표 하나. 앞 LiDAR 여유가 DIST + 0.15 m보다 짧으면 시작 안 함. 시간이 넘거나 Ctrl+C면 목표 취소. 결과를 odom과 LiDAR 앞뒤 거리로 보고. 도착 허용 반경이 0.25 m라서 0.6 m 이상으로 시험 |
| `nav_loop.py X1,Y1 X2,Y2 ... [--laps 3] [--first N] [--home X,Y,YAW_DEG \| start] [--timeout 60] [--csv OUT]` | Pi, Nav2 실행 중 | **로봇이 움직임.** 지도 좌표 경유점을 차례로 NavigateToPose 목표로 보내 여러 바퀴 돎(장애물 우회 시험). 목표 방향은 들어오는 방향, 목표마다 항상 경로를 새로 계산하는 트리(`navigate_to_pose_no_backup_replan.xml`) 요청. 구간 제한 시간, 연속 실패·배터리 저전압이면 멈춤, Ctrl+C면 목표 취소. error 102와 "성공인데 목표에서 멂"은 한 번 다시 보냄. `--home`은 시작 전과 끝에 그 자세로(위치 → 제자리 방향 맞추기, 허용 0.10 m·0.10 rad). 지도 위치를 10 Hz로 CSV에 씀. 예시와 주의점: [자율주행 실행 가이드](../../../docs/자율주행_실행가이드.md) 7-C |
| `frontier_check.py OUT.png [--min-size 0.35] [--potential 20] [--gain 1]` | PC, 실물 도메인 | 읽기만. explore_lite(326cf8a)와 같은 방법으로 지금 코스트맵의 탐색 경계를 계산해 그림으로 저장(빨강: 남는 경계, 주황: 크기 미달). 탐색을 시작하기 전에 첫 목표를 미리 봄. `--potential`은 `explore.yaml`의 `potential_scale`에 맞춤(3 cm 지도에서 33.3) |
| `record_slam_bag.sh [NAME [토픽 ...]]` | PC, bringup 뒤 | `/scan /odom /tf /tf_static /battery_state`(+ 뒤에 적은 토픽)를 `simulation/records/<날짜>/<RECORD_KIND, 기본 autoslam_real>/bags/NAME`(mcap)에 녹화. 주행 시험은 `RECORD_KIND=nav_real`에 `/cmd_vel_nav /cmd_vel_smoothed /cmd_vel /collision_monitor_state /plan /goal_pose`를 더함. 시작 전에 `/scan`·`/odom` 수신 확인, 같은 이름이 있으면 거부. Ctrl+C로 끝냄. 1 cm 후처리용 원본(`cartographer_rosbag_validate`가 읽는 것 확인). 분당 약 3 MB |
| `real_explore_watch.py START DURATION [INTERVAL] [STALL]` | Pi, 탐색 중 | 읽기만. INTERVAL초(기본 30)마다 한 줄: explore 상태, odom 위치·누적 거리, 몸 밖 최근접 점, 배터리 전압(최근 10초 중앙값), Nav2 목표·교체(`repl`)·성공·실패·복구, 충돌 감시 동작, 제어 주기 미달, TF 오류, CPU·온도. 다음 경우에 끝남: 탐색 완료, explore 종료, STALL초(기본 90) 동안 odom 5 cm 미만 이동, 배터리 `--low-v`(11.0 V) 미만. `--warn-v`(11.2 V) 미만이면 경고. 두 전압은 방전 곡선을 재기 전의 임시값. 이벤트는 `--nav2-log`, `--explore-log`(기본 `~/nav2_YYYYMMDD.log`, `~/explore_YYYYMMDD.log`)에서 START 이후만 셈 |
| `real_estop.sh` | Pi | explore_lite에 SIGINT를 보내고 Nav2 목표를 모두 취소. 그러면 속도가 0으로 줄고, 마지막 명령 0.5 s 뒤 diff_drive가 멈춤. bringup·Nav2·Cartographer는 그대로 둠. PC 주소가 바뀌었으면 `PC_IP=<주소> bash real_estop.sh` |

`real_explore_watch.py`의 `repl`은 explore가 진행 중인 목표를 새 목표로 바꾼 횟수입니다. Nav2(Lyrical)는 이때마다 "NavigatorMutex: Major error!"를 찍지만, 같은 종류의 이동 명령끼리 목표를 바꾸는 정상 동작이라 무시해도 됩니다(`nav2_core/behavior_tree_navigator.hpp`의 `startNavigating`). 2026-12-01 탐색 1~3에서 13번, 10번, 3번이었습니다.

실물을 움직이는 스크립트는 반드시 시간 제한과 LiDAR 검사를 넣고, Wi-Fi 지연을 피하려면 Pi에서 실행합니다. `ros2 run turtlebot3_manipulation_bringup robot_diagnostics`는 주행 명령 없이 LiDAR 여유와 `/odom` 시각 차이를 확인합니다.
