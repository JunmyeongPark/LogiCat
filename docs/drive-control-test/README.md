# 주행 control 실물 검증

logicat_control `control_master`가 `TrackGoal`(SPIN, STRAIGHT, NORMAL+APPROACH, REVERSE, STOP)을 실제 로봇에서 맞게 하는지 확인한다. 바퀴를 띄운 명령 확인(2단계), 바닥 기본 동작 0.08 m/s(3단계), 속도 0.15·0.20 m/s(4단계), 장애물 앞 정지와 막힘(5단계), planning A* 경로 그대로 보내기(6단계)를 했다.

## 결론 (2026-12-10)

| 항목 | 결과 | 근거 |
|---|---|---|
| 명령 방향, STOP, estop, 목표 교체, 빈 경로 | **통과** | 2단계 전부. estop 뒤 `/cmd_vel` 0까지 50 ms, 바퀴 정지 140 ms |
| 지연 | **통과** | odom·imu·TF 50 Hz, 나이 평균 3.8 ms, 최대 18 ms. 주행 중 TF 나이 최대 71 ms(기준 0.5 s) |
| 직선 경로 추종 (NORMAL) | **통과, 0.20 m/s까지** | 1.5 m 옆 오차 RMSE 0.50~0.83 cm. 0.08과 0.20이 같다 |
| 완만한 곡선 (차선 변경 S자, L자) | **통과, 0.20 m/s까지** | S자 RMSE 0.16~0.77 cm, 최대 1.36 cm 이하. L자 최대 2.46 cm(모서리, 0.08) |
| Nav2 경로 추종 (Smac Lattice) | **0.08도 경계** | 0.08 세 번: 최대 2.17 / 4.61 / 2.55 cm(한 번만 기준 안). 0.15·0.20: RMSE 1.5~2.4, **최대 4.3~5.9 cm** |
| 정밀 도착 (`precise_end`) | **실패 (판정 문제)** | 0.15·0.20에서 경로 끝에서 **4~7 cm 떨어졌는데 SUCCEEDED**. 아래 1번 |
| 제자리 회전 (SPIN) | **경계** | TF로는 0.03 rad 안. LiDAR로 재면 180°에서 2~5° 덜 돈다. 각도 기준끼리 2~4° 어긋나 0.03 rad는 측정 한계 |
| **후진 (STRAIGHT −, REVERSE)** | **실패 (위치 추정 문제)** | 0.20 m 명령에 실제 26~38 cm 후진. 아래 2번 |
| 90° 어긋난 출발 | **통과** | 제자리 회전(2 s, 밀림 1.6 cm) 뒤 출발 |
| **장애물 앞 정지, 막힘 감지 (5단계)** | **실패 (collision_monitor 설정)** | 상자를 **밀고 갔다**. 아래 5번 |
| planning A* 경로 (6단계, 0.20 m/s) | **동작함, 정밀도는 기준 밖** | 통 앞 1.38 m: SUCCEEDED, 끝 **1.7 cm**, 옆 오차 RMSE 2.18 / **최대 4.08 cm**. 0.21 m 짧은 경로는 회전 두 번 뒤 끝 2.7 cm에서 SUCCEEDED(1번 문제) |
| 센서 끊김 (6단계, 배터리 방전) | **control은 안전, 미션은 멈춤** | 0 명령 + RUNNING 유지, 실패 없음. 아래 6번 |

**속도 제안:** 직선과 완만한 곡선은 `v_normal` **0.20**까지 써도 된다. Nav2·A* 경로처럼 꺾임이 있는 경로는 **0.08**로 둔다(A*도 미션 기본 0.20에서 최대 4.08 cm). 0.08에서도 세 번 중 한 번만 기준(최대 2.5 cm) 안이었다. Lattice 경로의 급한 꺾임 때문이며, L_d 등 control 설정이나 경로 평활화를 봐야 한다. 0.10~0.12는 시험하지 않았다. 0.20에서는 바퀴 속도가 한계 0.23 m/s에 닿고, control이 v와 ω를 같이 줄였다(곡선 모양 유지 확인).

### 팀에 전달할 문제

1. **control: 끝 판정이 거리와 상관없이 통과될 수 있다.** `goal_checker.position_reached`는 "가장 가까운 점이 마지막 점"이면 끝까지의 거리를 보지 않는다(`goal_checker.py:48`). 경로 옆으로 지나가면 `precise_end`(2 cm)여도 4~7 cm 떨어진 채 SUCCEEDED가 된다. Nav2 경로는 끝에 같은 점이 반복되는(제자리 방향 맞추기) 경우가 많아서 잘 걸린다.
2. **localization: 후진하면 AMCL이 위치를 앞으로 끌어당긴다.** 후진 중 바퀴 `/odom`, `imu_odom`, TF odom→base는 실제 이동(LiDAR 측정)과 맞는다. 그런데 map→odom이 매번 +19~23 cm 움직여, TF가 실제 후진의 절반쯤만 센다. control은 TF를 믿으므로 0.20 m 명령에 1.5~1.9배 물러난다. 전진에서는 이런 일이 없다. 팔 쪽 스캔 점은 `/scan_filtered`에서 지워져 있다(0.5 m 안 남은 점 0개). 뒤쪽 약 ±35°는 비어 있다. 원인 후보는 AMCL 움직임 모델(alpha 0.2)과 넓은 likelihood(sigma_hit 0.2, z_rand 0.5)다. bag으로 AMCL을 다시 돌려 확인하는 일이 남았다. 실제 미션의 RETREAT(0.20 m 후진)가 위험하다.
3. **멈춘 뒤 움직임.** SUCCEEDED 뒤에도 바퀴가 약 0.3 s 더 돌아 2~5° 더 회전한다. 바퀴가 선 뒤에도 AMCL 보정으로 TF가 2 s 동안 2~4 cm 움직일 때가 있다. SUCCEEDED 직후 위치를 읽거나 팔을 움직이면 잠깐 기다리는 편이 낫다.
4. **Nav2 오류 208.** 통 0.5 m 앞에서 통을 보고 있으면 Lattice(후진 금지)가 돌아 나갈 경로를 못 찾았다. 제자리 SPIN 180° 뒤에는 찾았다.
5. **localization 키트: 장애물 앞에서 멈출 수 없다(5단계).** 로봇 정면 0.94 m에 LiDAR에 보이는 상자를 두고 직선을 보냈다. collision_monitor가 0.013 m/s까지 줄였지만 0이 되지 않아 범퍼가 닿았다. 닿는 순간 `scan_self_filter`가 몸 상자 + 2 cm 안의 점을 지워 상자가 스캔에서 사라졌다. 그러자 collision_monitor가 제한을 풀어 0.08 m/s로 밀고 갔다. 키트의 collision_monitor에는 approach(TTC 1.2 s) 영역뿐이고 정지 영역이 없다. 그래서 planning의 막힘 감지(명령 중 `/cmd_vel` 0이 2 s)는 걸릴 수 없다(이번에 0인 시간 0 s). control은 설계대로 RUNNING을 유지했다. 제안: 몸 앞 몇 cm의 stop 영역 추가(bringup `slam_navigation.launch.py`의 `stop_distance`와 같은 방식), 자기 몸 필터의 앞쪽 여유를 stop 영역보다 작게 두기. 바닥 물체처럼 LiDAR보다 낮은 장애물은 원래 보이지 않는다(3단계 충돌, 5단계 첫 시도).
6. **mission: 센서가 끊기면 미션이 끝없이 기다린다(6단계).** A* 경로를 14.6 s 따라가던 중 배터리가 나가 Pi가 끊겼다(`/odom`, `/scan`, TF 멈춤). control은 위치가 0.5 s보다 오래되면 0 명령을 내고 RUNNING에 `commanding` false로 45 s 기다렸다. 실패를 보내지 않는다. planning의 막힘 감지는 `commanding` true일 때만 걸리고, `mission.yaml`의 `path_tracker.response_timeout`은 0(꺼짐)이다. 그래서 위치가 끊기면 아무도 실패로 바꾸지 않는다. 제안: control이 위치가 몇 초 넘게 끊기면 FAILED(새 코드)를 보내거나, planning이 `response_timeout`을 켜기. 배터리가 다시 들어온 뒤 AMCL은 출발 위치로 초기화됐고, 경기장이 180° 대칭이라 스캔만으로 두 자세가 똑같이 맞았다(사람이 확인해야 했음).

### 측정 방법과 한계

- 기준 위치는 TF `map → base_footprint`(AMCL + imu_odom)이고, control이 쓰는 값과 같다. TF가 틀리면 control도 같이 틀린다(후진).
- TF와 별개로, 시험 앞뒤 정지 상태의 LiDAR 스캔을 서로 맞춰(point-to-line ICP) 회전각과 이동 거리를 쟀다(`lidar_angle.py`). 합성 시험 오차는 0.3° 미만이다. 맞은 점이 80% 아래면 참고값이다.
- 줄자는 쓰지 않았다(로봇 밑에 가려 읽기 어려움).
- 서쪽으로 갈 때는 바퀴가 LiDAR보다 8~11% 더 센다(바닥 경사·매트·케이블로 인한 미끄러짐 추정, 확인 안 함).

- 자세한 수치와 그래프: [2026-12-10/report.md](2026-12-10/report.md)

## 조건

- 로봇: Waffle MPX + 팔(robot:=team), 경기장 지도 `maps/arena_p3`. Pi는 bringup만, PC는 localization 키트(`yawcomp_localization_kit`, AMCL 4 Hz, imu_odom, scan_self_filter, collision_monitor), control_master, Nav2 planner_server만(`nav_planner.launch.py`, 팀 `nav2.yaml` 그대로).
- control 설정은 기본 `control.yaml`이고 `longitudinal.v_normal`만 바꿨다(0.08, 0.15, 0.20). 설정 사본과 git 버전은 `2026-12-10/meta/`에 있다.
- 시험마다 ros2 bag(`/tf`, `/scan_filtered`, `/odom`, `/odom_imu`, `/amcl_pose`, `/track/*`, `/cmd_vel*`)을 남겼다. 크기(68 MB) 때문에 저장소에는 넣지 않았다. 측정 PC의 `drive-verify/evidence/2026-12-10/data/bags/`에 있다.

## 다시 하기

PC, 같은 도메인에서 bringup, localize, control_master가 떠 있을 때(Nav2 경로 시험은 `ros2 launch tools/drive_verify/nav_planner.launch.py`도):

```bash
tools/drive_verify/run_test.sh s3c_line150_1 line 1.5                                    # bag + 기록 + LiDAR 측정
tools/drive_verify/run_test.sh s3f_nav_1 nav --goal 1.80,1.00,0 --approach 0.30 --precise
tools/drive_verify/run_test.sh s6_astar_bin1 astar --goal 1.80,1.00,0 --lead 0.12 --approach 0.30 --precise   # planning A*
python3 tools/drive_verify/scan_map_align.py --out <dir> --reloc [--guess x,y,yaw_deg]   # 스캔으로 위치 다시 잡기
python3 tools/drive_report.py docs/drive-control-test/<날짜>                              # 그래프와 report.md
```

`track_goal_cli.py` 명령은 `spin`, `straight`, `line`, `lshape`, `scurve`, `wp`, `nav`, `astar`, `reverse`, `stop`이다. `astar`는 logicat_mission의 A*(`plan_astar`, mission.yaml 값, 끝 직진 lead)를 그대로 부르는 `tools/drive_verify/mission_astar/`를 먼저 빌드해 둔다(ROS 환경에서 `cmake -B build && cmake --build build`, `liblogicat_mission_core.so` 필요). 시험마다 한 줄을 `<날짜>/trials.csv`에 적는다(기대, 결과, 따로 확인, 통과). `<날짜>/data/` 아래 원본으로 같은 리포트를 다시 만들 수 있다.
