# 주행 control 실물 검증 리포트 (2026-12-10)

근거 원본: `data/<시험>/`, 설정·버전: `meta/`, 노드 로그: `logs/`. 이 파일과 그래프는 `drive_report.py`로 원본에서 다시 만든다.

## 요약 그래프

### 제자리 회전 각도 오차

![summary_spin.png](summary_spin.png)

TF는 거의 모두 허용 띠 안이지만 LiDAR로 재면 180°에서 3~5° 덜 돈다. 두 기준이 2~4° 어긋나서 0.03 rad 판정은 측정 한계에 걸린다.

### 직선 이동 거리: TF 대 실제

![summary_distance.png](summary_distance.png)

전진은 대각선 근처(서쪽 방향은 바퀴가 8~11 % 더 셈)다. 후진(빨강)은 셋 모두 대각선 훨씬 위다: TF가 실제 후진 거리의 절반쯤만 세서 control이 더 물러난다.

### 경로 추종 옆 오차

![summary_tracking.png](summary_tracking.png)

직선·S자는 0.20 m/s까지 기준 안이다(v20_line150_1의 최대 3.4 cm는 멈춘 뒤 AMCL이 TF를 민 값). Nav2 경로(nav)는 0.08에서도 세 번 중 한 번만 기준 안이고, 0.15·0.20에서는 최대 4~6 cm다. scurve_1은 시작부터 38° 어긋난 시험 경로 탓. reverse는 TF 기준으로는 작지만 TF 자체가 틀렸다(위 그래프).

## 시험별 결과

| 단계 | 시험 | 기대 | 결과 (TF·control 기록) | 따로 확인 (눈·LiDAR) | 통과 | 메모 |
|---|---|---|---|---|---|---|
| 1 | latency | odom/imu/TF 나이 50 ms 미만, scan 약 100 ms, 시계 차 0.1 s 미만 | odom/imu/TF 50 Hz, 평균 3.8 ms, p95 6.6 ms, 최대 18 ms; scan 10 Hz 평균 104 ms; chrony RMS 0.48 ms | - | 통과 | scan 나이는 LiDAR가 한 바퀴 시작 시각을 찍기 때문 |
| 2 | spin_noTF | - | TF map->base_footprint 없음; 아무것도 안 보냄 | 바퀴 안 움직임 | 해당 없음 | localize가 꺼져 있었음; 백그라운드로 다시 켬 |
| 2 | spin_stop | w>0, 바퀴가 떠 있으니 끝나지 않음, STOP -> CANCELED + 0 명령 | w 0..+0.6, /cmd_vel = /cmd_vel_smoothed, CANCELED "stopped by goal", 0 명령 | 왼쪽 바퀴 뒤로, 오른쪽 앞으로(반시계) | 통과 |  |
| 2 | straight_fwd | v>0, SUCCEEDED로 끝남 | SUCCEEDED, v 최대 0.075(감속 구간 0.40 m), 바퀴 odom +0.308 m | 두 바퀴 앞으로 | 통과 | wheels_reversed=false 확인 |
| 2 | straight_back | v<0 | v 최소 -0.029, 바퀴 odom -0.43 m, 안 끝남 -> 15 s 뒤 도구가 STOP | 두 바퀴 뒤로 | 통과 | 안 끝난 이유: 바퀴가 떠 있어 LiDAR는 움직임을 못 보고 AMCL이 지도 위치를 앞으로 당김(+0.40 m). 바닥 시험은 실제 거리와 비교해야 함. 시험 내내 collision_monitor approach(TTC 1.2 s)가 켜져 /cmd_vel이 control 명령보다 느렸음(logs/collision_monitor_events.txt). 이 회차는 cmd_vel_smoothed 기록 없음 |
| 2 | estop | CANCELED estop, 바퀴 바로 정지 | estop 50 ms 뒤 /cmd_vel 0(이미 보낸 명령 2개), 140 ms에 바퀴 0.05 rad/s 미만, CANCELED "estop" | - | 통과 |  |
| 2 | replace | 이전 목표 CANCELED + 새 목표 RUNNING이 /track/status에 둘 다 | goal1 CANCELED "replaced by goal", goal2 RUNNING 뒤 STOP으로 CANCELED; w + -> - -> 0 | - | 통과 | 1.5 s에 collision_monitor approach가 0.12 s 동안 w 0.6 -> 0.3으로 줄임(띄운 로봇 근처의 무언가). control 문제 아님 |
| 2 | empty_path | FAILED 103, 움직임 없음 | FAILED 103 "empty path", cmd_vel 메시지 0개 | - | 통과 |  |
| 3 | start_alignment | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | AMCL (0.631, 0.552, 1.3도): 중앙값 5.1 cm, 5 cm 안 48% | - | 실패 | 로봇이 (0.55, 0.55)에 없었음; 스캔 격자 탐색 최적 (0.65-0.70, 0.62-0.67, -1도). 내가 띄운 localize가 사용자 것과 약 30 s 겹쳐 돎 |
| 3 | start_after_initialpose | 중앙값 2.5 cm 이하 | AMCL (0.663, 0.644, -1.6도): 중앙값 2.2 cm, p90 3.0 cm, 5 cm 안 97% | - | 통과 | x는 몇 cm 불확실(0.65-0.70이 똑같이 맞음) |
| 3 | spin_p90_1 | 각도 오차 0.03 rad 이하로 SUCCEEDED (TF) | SUCCEEDED; 끝 상태 1.5418 rad(오차 0.029); 몇 초 뒤 tf2_echo로 -2.9도에서 86.36도 = 1.558 rad(오차 0.013) | 줄자 측정 없음 | 통과 | control은 오차가 spin_tolerance보다 작아지는 순간 멈춰서 끝 상태 각도가 허용치 끝에 걸림; 멈춘 뒤 약 1도 더 돎. bag 없음(ros2 bag에 --topics 필요), run_test.sh에서 고침 |
| 3 | spin_p90_2 | 각도 오차 0.03 rad 이하로 SUCCEEDED (TF) | SUCCEEDED; 끝 상태 1.5422 rad(오차 0.029); 2 s 뒤 1.5358(오차 0.035); 중심 밀림 1.7 cm | LiDAR 스캔 맞춤(정지 스캔 16x16): 1.5602 rad = 89.39도(오차 0.011), std 0.19도 | 통과(LiDAR) | 2 s 뒤 TF는 1.5358(오차 0.035): 멈춘 뒤 로봇은 서 있는데 TF 방향이 +1.6도 넘었다가 1.5 s에 1.7도 돌아옴. 스캔으로는 실제 89.4도 |
| 3 | spin_p90_3 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 1.5420(오차 0.029); 2 s 뒤 TF 1.5555(오차 0.015) | LiDAR: 1.5786 rad = 90.45도(오차 +0.008), std 0.55도, rms 1.4 cm, 맞은 점 88% | 통과 |  |
| 3 | spin_m90_1 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 -1.5427(오차 0.028); 2 s 뒤 TF -1.5416(오차 0.029) | LiDAR: -1.5453 rad = -88.54도(오차 0.025, 덜 돎), std 0.68도, rms 1.41 cm, 맞은 점 87% | 통과 |  |
| 3 | spin_m90_2 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 -1.5439(오차 0.027); 2 s 뒤 TF -1.5722(오차 0.001) | LiDAR: -1.5496 rad = -88.79도(오차 0.021, 덜 돎), std 0.44도, rms 1.42 cm, 맞은 점 88% | 통과 |  |
| 3 | spin_m90_3 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 -1.5422(오차 0.029); 2 s 뒤 TF -1.5659(오차 0.005) | LiDAR: -1.5416 rad = -88.33도(오차 0.029, 덜 돎), std 0.27도, rms 0.85 cm, 맞은 점 97% | 통과 |  |
| 3 | spin_p180_1 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 3.1138(오차 0.028); 2 s 뒤 TF 3.1209(오차 0.021); 중심 밀림 5 cm | LiDAR: 3.1013 rad = 177.69도(오차 0.040, 덜 돎), std 0.27도, rms 0.75 cm, 맞은 점 96% | 실패(LiDAR) | LiDAR로 처음 0.03 초과; 약속대로 여기서 연속 시험 중단. p90_2~p180_1 누적: LiDAR +91.9도, TF(AMCL 기준) +89.9도 |
| 3 | spin_m180_1 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 끝 상태 -3.1136(오차 0.028); 2 s 뒤 TF -3.1186(오차 0.023); 중심 밀림 4 cm | LiDAR: -3.1145 rad = -178.45도(오차 0.027), std 0.49도, 맞은 점 89% | 통과(LiDAR) | 동쪽을 보게 돌리려고 추가로 보낸 -pi |
| 3 | straight_p50_1 | 거리 오차 1 cm 이하, 방향 유지 | SUCCEEDED, 끝에서 TF 0.497 m; 그런데 방향이 +1.5 -> -13.3도(TF), lateral_error 최대 2.9 cm | IMU 자이로와 LiDAR 모두 오른쪽으로 약 14도 돌았다고 함; 바퀴 odom은 왼쪽 +32도(control이 바로잡으려 w 최대 +0.257). LiDAR(0.5 m 출발 추정): -14.44도, 38.2 cm 이동(rms 0.85 cm, 맞은 점 99%), TF는 2 s 뒤 48.5 cm: AMCL이 미끄러짐 약 10 cm를 그대로 가짐 | 실패 | 사용자: 다른 장애물에 부딪힘(collision_monitor가 못 멈춤). 4.8 s(v 0.05)부터 바퀴는 왼쪽으로 돌리는데 몸은 오른쪽으로 약 0.1 rad/s: 약 46도 차이 = 바퀴 미끄러짐 또는 무언가에 걸림. 여기 LiDAR 이동(16.8 cm)은 틀림: 긴 이동은 ICP에 출발 추정이 필요 |
| 3 | restart_after_collision | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | summary.txt 참고 | 사용자 확인: 서쪽 벽에서 약 52 cm, 동쪽을 봄 | 통과 | 두 자세가 똑같이 맞음: (0.60, 0.88, 2도)와 (1.80, 1.12, 182도). 경기장이 (1.2, 1.0) 기준 180도 회전 대칭이라 길 잃은 AMCL이 반대편 자세에 붙을 수 있음 |
| 3 | straight_p50_2 | 거리 오차 1 cm 이하, 방향 유지 | SUCCEEDED; TF 0.496 m, 회전 0.003 rad; 바퀴 odom 0.498 m; lateral_error 최대 0.47 cm; v 최대 0.10 | LiDAR: 49.5 cm 이동(오차 0.5 cm), 0.10도, rms 1.1 cm, 맞은 점 98% | 통과 | 충돌 뒤 사용자가 길을 치움 |
| 3 | straight_m20_1 | 거리 오차 1 cm 이하, 방향 유지 | -0.05 m/s로 8.6 s 뒤 SUCCEEDED; 끝에서 TF 0.196 m(그 뒤 0.152 m로 앞으로 밀림); 바퀴 odom 0.426 m | LiDAR: 37.9 cm 후진(오차 17.9 cm), -0.49도, rms 0.87 cm, 맞은 점 96% | 실패 | 후진 중 AMCL이 위치를 앞으로 당김: map->odom x가 0.097 -> 0.373 m, odom_imu는 바퀴대로 0.41 m 후진. control은 TF를 믿어서 약 18 cm 더 후진. 2단계(바퀴 띄움)와 같은 양상. AMCL: DifferentialMotionModel alpha 0.2, likelihood_field, update_min_d 0, 4 Hz |
| 3 | reloc_after_reverse | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | 서 있는 동안 AMCL이 x 0.856(15 cm 어긋남)에 머묾; 다시 잡은 뒤 (0.707, 0.864, 1.2도) 중앙값 2.1 cm, 5 cm 안 98% | - | 통과 | 서 있을 때 AMCL이 스스로 돌아오지 않음: 여기서는 x 구속이 약함. 원인 후보 sigma_hit 0.2 m(5 cm 지도에 넓은 likelihood)와 z_rand 0.5. 확인 필요, 바꾸지 않음 |
| 3 | straight_p40_1 | 거리 오차 1 cm 이하, 방향 유지 | SUCCEEDED; TF 0.406 m, 회전 0.003 rad; 바퀴 odom 0.415 m; lateral_error 최대 0.46 cm | LiDAR: 41.7 cm 이동(오차 1.7 cm), 0.24도, 맞은 점 97% | 경계 | 치운 바닥 안에 있으려고 0.5 대신 0.4; LiDAR로 1.7 cm 더 감(0.5 m 회차는 0.5 cm) |
| 3 | straight_m20_2 | 거리 오차 1 cm 이하 | 안 끝남: 6 s에 도구가 STOP, TF는 0.184 m 후진; 바퀴 odom 0.298 m | LiDAR: 26.5 cm 후진(TF 18.4 cm), 0.31도, 맞은 점 97% | 실패 | 재현: 후진 중 AMCL이 또 앞으로 당김(이번 map->odom x +0.131 m); TF가 후진 거리를 30~50% 적게 셈 |
| 3 | prep_spin_p180 | 3a/3b와 같음 | SUCCEEDED; 2 s 뒤 TF 3.1022 rad | LiDAR 177.22도(오차 0.048, 덜 돎), 맞은 점 95% | 실패(LiDAR) | 3c 출발점 (0.40, 0.86) 동쪽으로 옮기기 |
| 3 | prep_straight_p45 | 3a/3b와 같음 | SUCCEEDED; TF 0.441 m | LiDAR 42.1 cm 이동(오차 -2.9 cm), 0.33도, 맞은 점 98% | 실패 | 3c 출발점 (0.40, 0.86) 동쪽으로 옮기기 |
| 3 | prep_spin_m180 | 3a/3b와 같음 | SUCCEEDED; 2 s 뒤 TF -3.1339 rad | LiDAR 182.18도(오차 0.038, 덜 돎), 맞은 점 84% | 실패(LiDAR) | 3c 출발점 (0.40, 0.86) 동쪽으로 옮기기 |
| 3 | line150_1 | SUCCEEDED, 끝 0.25 m / 0.25 rad 안; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 경로 끝 23.4 cm 전 정지(NORMAL 허용 0.25 m 안), TF 1.250 m; 옆 오차 RMSE 0.51 cm, 최대 1.38 cm; v 최대 0.080, w ±0.10 안; TF 나이 최대 45 ms | LiDAR: 124.3 cm 이동(2 s 뒤 TF 126.6), 2.96도(TF 0.1도), rms 2.3 cm, 맞은 점 80%(긴 이동이라 맞춤이 약함) | 통과 | 경로 추종은 기준 0.81 / 2.23 cm 안. LiDAR와 TF의 방향 차 3도는 아직 설명 안 됨 |
| 3 | ret2_spin_p180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 3.1078 rad | LiDAR 176.23도(오차 0.066, 덜 돎), rms 1.92 cm, 맞은 점 83% | 실패(LiDAR) | 3c 출발점으로 돌아가기 |
| 3 | ret2_straight | 거리 오차 1 cm 이하 | SUCCEEDED; TF 1.223 m(명령 1.219) | LiDAR 116.6 cm 이동(오차 -5.3 cm), 0.25도, rms 0.92 cm, 맞은 점 92% | 실패 | 3c 출발점으로 돌아가기 |
| 3 | ret2_spin_m180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF -3.1093 rad | LiDAR 177.07도(오차 0.051, 덜 돎), rms 1.31 cm, 맞은 점 84% | 실패(LiDAR) | 3c 출발점으로 돌아가기 |
| 3 | line150_2 | SUCCEEDED, 끝 0.25 m / 0.25 rad 안; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.58 cm, 최대 1.03 cm, 경로 끝 25.99 cm 전 정지; TF 1.240 m, 0.0453 rad | LiDAR 123.5 cm 이동, 4.38도, rms 1.95 cm, 맞은 점 79% | 통과 | 3c 반복 |
| 3 | ret3_spin_p180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 3.1029 rad | LiDAR 175.96도(오차 0.070, 덜 돎), rms 2.02 cm, 맞은 점 81% | 실패(LiDAR) | 3c 출발점으로 돌아가기 |
| 3 | ret3_straight | 거리 오차 1 cm 이하 | SUCCEEDED; TF 1.299 m(명령 1.309) | LiDAR 124.2 cm 이동(오차 -6.7 cm), 3.14도, rms 2.01 cm, 맞은 점 89% | 실패 | 3c 출발점으로 돌아가기 |
| 3 | ret3_spin_m180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF -3.1149 rad | LiDAR 175.30도(오차 0.082, 덜 돎), rms 1.27 cm, 맞은 점 84% | 실패(LiDAR) | 3c 출발점으로 돌아가기 |
| 3 | line150_3 | SUCCEEDED, 끝 0.25 m / 0.25 rad 안; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.69 cm, 최대 2.50 cm, 경로 끝 25.01 cm 전 정지; TF 1.251 m, 0.0748 rad | LiDAR 120.3 cm 이동, 4.74도, rms 1.91 cm, 맞은 점 80% | 통과 | 3c 반복 |
| 3 | abs_heading_check | - | TF (1.774, 0.916, 10.16도); 지도 맞춤 (1.814, 0.946, 12.01도, std 0.23) | - | 참고 | 여기서 AMCL 절대 방향은 약 1.9도, 위치는 약 5 cm 어긋남. 180도 회전에서 LiDAR 스캔끼리, TF, 스캔-지도가 2~4도씩 다름. 그래서 0.03 rad 회전 기준은 이 도구들로 확인할 수 있는 한계에 걸림 |
| 3 | line60_h90_1 | 먼저 제자리 회전(목표점이 45도 넘게 벗어남), 8도 안이면 출발; SUCCEEDED | SUCCEEDED; w 0.80(rotate_w)으로 2.05 s 제자리 회전, 그동안 1.6 cm만 밀림; 방향 88.9도에서 출발(경로 100.1도, 목표점 8도 안); 그 뒤 옆 오차 RMSE 0.46 cm, 최대 1.89 cm; 끝 23 cm 전 정지 | LiDAR: 85.63도(TF 89.3), 29.6 cm 이동, rms 2.3 cm, 맞은 점 83% | 통과 | 출발 회전 중에도 /track/status mode는 NORMAL(1): 회전은 SPIN 모드가 아니라 NORMAL 안의 TURN 단계(lateral_controller.py:132). 사용자는 북쪽 0.7 m에 벽이 있을 거라 봤지만 공간은 충분했음 |
| 3 | lshape_1 | SUCCEEDED, 106 없음; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.76 cm, 최대 2.46 cm; 끝 23 cm 전 정지; v 0..0.080, w 최대 0.86(모서리 제자리 회전); 오류 코드 0만 | LiDAR: 91.24도(TF 92.2), 44.9 cm 이동, rms 1.0 cm, 맞은 점 89% | 통과 | 최대 2.46 cm는 기준 2.23 cm보다 크지만 약 2.5 안 |
| 3 | prep_spin_p80 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 1.3758 rad(오차 0.024) | LiDAR 79.48도 = 1.3872 rad(오차 0.013) | 통과 | S자를 위해 남쪽을 보게 돌림 |
| 3 | scurve_1 | SUCCEEDED, 106 없음; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 1.58 cm, 최대 3.10 cm; 끝 27 cm 전 정지; v 0..0.080, w -0.58..0.79; 오류 코드 0만 | LiDAR: 26.81도(TF 27.1), 53.4 cm 이동, rms 1.1 cm, 맞은 점 95% | 실패 | 시험 경로가 시작부터 로봇 방향과 38도 어긋남(사인 기울기 2 pi A / L). 최대 3.1 cm는 0.1 m 지점; 0.3 m 뒤로는 ±1.2 cm 안. 경로도 급함: 최소 반경 L^2/(4 pi^2 A) = 0.16 m, 앞보기 L_d 0.12 m라 pure pursuit가 안쪽으로 질러 감. 완만한 S로 다시 함(scurve_2) |
| 3 | prep_spin_p116 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 2.0080 rad(오차 0.022) | LiDAR 114.80도 = 2.0036 rad(오차 0.026), std 0.72도 | 통과 | 내 부호 실수: -63도 + 116 = 52도(북동), 서쪽이 아님. 그래서 S자가 북동쪽 빈 바닥으로 감 |
| 3 | scurve_2 | SUCCEEDED, 106 없음; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.77 cm, 최대 1.36 cm; 끝 25 cm 전 정지; v 0..0.080, w -0.40..0.21; 오류 코드 0만 | LiDAR: 10.26도(TF 8.4), 57.6 cm 이동(TF 57.7), rms 0.5 cm, 맞은 점 99% | 통과 | 서쪽 대신 (1.33, 0.97)에서 북동쪽으로 감(prep_spin_p116 참고). 사용자가 멈춘 뒤 시계 방향으로 더 도는 것을 봄: 마지막 0.3 s에 control이 NORMAL 허용 0.25 rad 안으로 방향을 맞추려 w -0.40(align_w)으로 제자리 회전(73 -> 66도, 경로 끝 52도) 뒤 SUCCEEDED. 0 명령 뒤에도 바퀴가 약 0.3 s 더 돎(+0.15 s에 -0.397, +0.30 s에 -0.218 rad/s): SUCCEEDED 뒤 약 5도 더 회전 |
| 3 | nav_bin1_precise_1 | 끝 0.30 m에서 NORMAL -> APPROACH; 끝 2 cm, 방향 0.05 rad 안에서 SUCCEEDED; 106 없음 | SUCCEEDED; 20.7 s까지 NORMAL, 20.7-28.5 s APPROACH; SUCCEEDED 때 (1.790, 1.001, 2.5도) = 1.0 cm / 0.044 rad; 2 s 뒤 (1.793, 0.981, -0.4도) = 2.0 cm / 0.007 rad; 옆 오차 RMSE 0.74 cm, 최대 2.17 cm; v 최대 0.080 | LiDAR: -67.0도(TF -65.2), 처음-끝 58.9 cm(TF 57.1), rms 2.7 cm, 맞은 점 83% | 통과 | 첫 Nav2 경로. SUCCEEDED 뒤 1.9 cm 움직임(관성 또는 AMCL), 2 cm 기준 끝 |
| 3 | reverse20_1 | REVERSE SUCCEEDED; 실제 이동 0.20 m ± 2 cm | TF 기준 SUCCEEDED: 끝에서 0.180 m, 2 s 뒤 0.166 m; 옆 오차 RMSE 0.16 cm, 최대 0.50 cm; v -0.050, mode 3만 | LiDAR: 34.5 cm 후진(바퀴 37.4 cm), -0.74도, rms 1.9 cm, 맞은 점 93% | 실패 | STRAIGHT -0.20 두 번과 같음: 후진 중 AMCL이 위치를 앞으로 당겨 TF가 실제의 절반쯤만 셈. 그래서 20 cm 명령에 실제 34.5 cm. AMCL이 15~20 cm 어긋남, 다음 시험 전에 위치 다시 잡기 |
| 3 | reloc_after_reverse3 | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | TF (1.531, 0.945, -0.8도) -> (1.474, 0.944, -4.8도), 6.0 cm 보정; 중앙값 2.1 cm, p90 2.9 cm, 5 cm 안 99% | - | 통과 | 후진 뒤 TF가 1.62에서 1.53으로 스스로 돌아와 있었음; LiDAR로 계산한 실제 x는 1.795 - 0.345 = 1.45 |
| 4 | v15_nav_start_1 | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED, NORMAL 0-9.6 s 뒤 APPROACH 26 s까지; 그런데 (0.498, 0.909)에서 멈춤: 경로 끝에서 6.6 cm; 옆 오차 RMSE 2.44 cm, 최대 5.48 cm | LiDAR 맞춤 실패(맞은 점 60% 미만, 1 m 이동에 고리 모양 경로) | 실패 | control 문제: goal_checker.position_reached는 "가장 가까운 점이 마지막 점"이면 거리 제한 없이 통과시켜, 끝 옆 6 cm를 지나가도 precise_end로 SUCCEEDED(goal_checker.py:48). Nav2 목표 허용(0.25)으로 경로 끝도 요청 목표에서 4 cm 옮겨짐. 0.15의 추종 오차는 0.08의 2~3배(0.08 nav: RMSE 0.74, 최대 2.17) |
| 4 | v15_line150_1 | 3c와 같음: SUCCEEDED; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 끝 24.5 cm 전 정지; 옆 오차 RMSE 0.50 cm, 최대 1.55 cm(0.08의 3c: 0.51-0.69 / 1.03-2.50) | LiDAR 126.3 cm 이동(TF 125.5), -2.14도(TF -0.1), rms 2.2 cm, 맞은 점 79% | 통과 | 직선은 0.15에서도 0.08만큼 좋음 |
| 4 | v15_nav_start_2 | Nav2 경로 | Nav2 오류 208 'no valid path found'; 아무것도 안 보냄 | - | 해당 없음 | 로봇이 가운데 통 0.5 m 앞에서 통을 봄; 후진 없는 Smac lattice가 돌아 나갈 길을 못 찾음. 묶음을 여기서 멈춤 |
| 4 | v15_prep_spin_p180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 3.0982 rad(오차 0.043) | LiDAR 176.66도(오차 0.058, 덜 돎), 맞은 점 82% | 실패(LiDAR) | Nav2 208 뒤 추가; 3단계와 같은 180도 덜 돎 |
| 4 | v15_nav_start_2 | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED(NORMAL 뒤 APPROACH), (0.459, 0.912, 2.8도) = 경로 끝에서 4.0 cm; 옆 오차 RMSE 1.53 cm, 최대 5.32 cm; 멈춘 뒤 바퀴는 서 있는데 TF가 2 s에 동쪽으로 3.8 cm 밀림(AMCL) | bag 없음: 앞의 208 시도와 같은 태그라 ros2 bag이 기존 폴더를 거부(이제 run_test.sh가 같은 태그를 거부) | 실패 | v15_nav_start_1과 같음: 옆 오차가 0.08의 2배, 끝에서 4 cm인데 SUCCEEDED(goal_checker.py:48) |
| 4 | v15_scurve_1 | 3e와 같음: SUCCEEDED; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.34 cm, 최대 0.54 cm; 끝 25 cm 전 정지 | LiDAR 57.4 cm 이동(TF 57.6), 13.47도(TF 11.1), rms 1.3 cm, 맞은 점 95% | 통과 | 완만한 S는 0.15에서도 괜찮음(0.08: 0.77 / 1.36) |
| 4 | v20_nav_start_1 | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED, 경로 끝에서 6.7 cm; 옆 오차 RMSE 2.05 cm, 최대 4.33 cm; v 최대 0.196, |w| 최대 1.27, 바퀴 속도 한계 0.23 | LiDAR 54.1 cm 이동(TF 57.2), -13.79도(TF -16.2), rms 1.1 cm, 맞은 점 90% | 실패 | 0.15와 같은 끝 판정 문제 |
| 4 | v20_line150_1 | 3c와 같음: SUCCEEDED; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 끝 24.7 cm 전 정지; 옆 오차 RMSE 0.83 cm, 최대 3.42 cm; v 0.200, 바퀴 속도 0.230(한계) | LiDAR 126.4 cm 이동(2 s 뒤 TF 128.2), 0.63도, rms 3.2 cm, 맞은 점 77% | 통과 | 최대 3.4 cm는 마지막 0.1 s, 멈춘 뒤: 바퀴는 서 있는데 2 s 동안 TF가 (1.785, 0.884) -> (1.813, 0.857)로 밀림(AMCL). 달리는 동안은 0.7 cm 아래(status lateral_error 최대 0.69 cm) |
| 4 | v20_prep_spin_p180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 3.1017 rad(오차 0.040) | LiDAR 177.97도(오차 0.036, 덜 돎), 맞은 점 84% | 실패(LiDAR) | 회전 속도는 v_normal과 무관(|w| 둘 다 0.60) |
| 4 | v20_nav_start_2 | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED, 경로 끝에서 5.8 cm; 옆 오차 RMSE 1.87 cm, 최대 5.92 cm; 바퀴 속도 한계 0.23 | LiDAR 132.1 cm 이동(TF 127.9), -178.05도(TF -176.8), rms 1.8 cm, 맞은 점 86% | 실패 | 0.15와 같은 끝 판정 문제 |
| 4 | v20_scurve_1 | 3e와 같음: SUCCEEDED; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 0.16 cm, 최대 0.44 cm; v 0.200, 바퀴 속도 0.230(한계: v와 w를 같이 줄임) | LiDAR 58.1 cm 이동(TF 58.7), 11.88도(TF 11.6), rms 1.3 cm, 맞은 점 95% | 통과 |  |
| 5 | prep_nav_start | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 1.46 cm, 최대 4.61 cm; 2 s 뒤 TF (0.519, 0.888), 경로 끝에서 9.1 cm | - | 실패 | 0.08 Nav2 경로도 이번엔 기준 초과(3f 0.08은 0.74 / 2.17): 0.08 Nav2 통과는 반복되지 않음 |
| 5 | box_line_1 | collision_monitor가 상자 앞에서 감속·정지; commanding true에 /cmd_vel 0이 2 s 넘게; control은 RUNNING 유지 | 감속 없음: /cmd_vel = /cmd_vel_smoothed(0.080) 끝까지; 보통 직선처럼 1.25 m 뒤 SUCCEEDED; 옆 오차 RMSE 0.55 cm | LiDAR /scan_filtered 정면에 먼 벽보다 가까운 점이 한 번도 없음(출발 스캔 0도에서 1.80 m): 상자가 스캔 높이에 없음 | 실패 | 상자를 경로 남쪽에 둠(사용자 확인) |
| 5 | ret_spin_p180 | 각도 오차 0.03 rad 이하로 SUCCEEDED | SUCCEEDED; 2 s 뒤 TF 3.1190 rad(오차 0.023) | LiDAR 177.09도(오차 0.051, 덜 돎) | 실패(LiDAR) | 5단계 출발점으로 돌아가기, 사용자가 상자 치움 |
| 5 | ret_nav_start | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; 옆 오차 RMSE 1.24 cm, 최대 2.55 cm; 2 s 뒤 경로 끝에서 4.4 cm | LiDAR -177.28도 | 실패 | 0.08 Nav2 추종이 또 기준을 조금 넘음 |
| 5 | box_line_2 | collision_monitor가 상자 앞에서 감속·정지; commanding true에 /cmd_vel 0이 2 s 넘게; control은 RUNNING 유지 | 실패: 로봇이 상자를 밀고 감(사용자 확인). 11~15 s에 /cmd_vel이 0.013 m/s까지 줄었지만(approach) 0이 아님 -> 막힘 조건 없음(명령 중 /cmd_vel 0인 최장 시간 0 s). 14.5 s부터 상자 앞면이 LiDAR에서 0.18 m로 고정(닿아서 밀림), 16~17 s에 상자 점이 /scan_filtered에서 사라지고 /cmd_vel이 0.080으로 돌아감; 1.25 m 뒤 SUCCEEDED | scan_filtered: 처음 0.96 m 앞 상자 점, 0.18 m까지 다가온 뒤 사라짐 | 실패 | 키트 설정 두 가지 때문에 멈출 수 없음: (1) collision_monitor에 approach(TTC 1.2 s) 영역뿐이고 정지 영역이 없어 닿을 때까지 기어감; (2) scan_self_filter가 몸 상자 + 여유 안의 점을 모두 지워, 범퍼에 닿은 장애물이 사라지고 collision_monitor가 제한을 풂. planning의 막힘 감지(commanding이고 /cmd_vel 0이 2 s)는 걸릴 수 없음. control 자체는 설계대로(RUNNING 유지, 자체 시간 제한 없음) |
| 6 | astar_to_start | 미션 주행처럼 SUCCEEDED, 끝 2 cm 이하 | 안 끝남: 제자리 약 170도 회전, 끝 0.20 m 전까지 추종(옆 오차 RMSE 1.54 cm, 최대 2.91 cm, 11.1 s부터 APPROACH), 14.6 s에 Pi가 끊김(bringup 노드 없음, ping 안 됨): /odom, /scan, TF 멈춤. control은 0 명령, RUNNING, commanding false로 45 s 기다림(오래된 위치: 멈추고 기다림, 실패 없음), 60 s에 도구가 STOP | - | 해당 없음 | 배터리 방전(사용자 확인). control은 안전하게 동작. 미션 참고: commanding이 false면 planning 막힘 감지가 걸리지 않고, mission.yaml의 path_tracker.response_timeout도 0(꺼짐)이라 센서가 끊기면 미션이 끝없이 기다릴 수 있음 |
| 6 | reloc_after_battery | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | 맞지 않음: (1.036, 0.965, -127.3도) 중앙값 20.5 cm, 5 cm 안 21% | - | 실패 | 배터리 교체 때 로봇이 옮겨짐. 경기장 전체 탐색에서 완벽히 맞는 자세 2개(대칭): (0.69, 0.70, 0도)와 (1.68, 1.30, 180도). 사용자 확인: 남서쪽, 동쪽 봄 |
| 6 | reloc_after_battery_2 | 스캔이 벽에 맞음: 중앙값 2.5 cm 이하 | (0.691, 0.704, -1.8도): 중앙값 1.8 cm, p90 2.6 cm, 5 cm 안 100% | 사용자 확인: 남서쪽에서 동쪽 | 통과 |  |
| 6 | astar_to_start_2 | 미션 주행처럼 SUCCEEDED, 끝 2 cm 이하 | SUCCEEDED; 경로 0.21 m(approach 0.30보다 짧아 처음부터 APPROACH): 제자리 시계 방향 약 150도 회전, 0.04 m/s로 0.16 m, 다시 반시계 약 150도 돌아 방향 0으로 맞춤. SUCCEEDED 때 경로 끝에서 2.7 cm; 2 s 뒤 4.5 cm; 옆 오차 RMSE 2.39 cm, 최대 5.12 cm(회전 중 중심 밀림) | LiDAR 12.2 cm 이동(TF 15.8, 바퀴 15.1), -3.29도, rms 0.39 cm, 맞은 점 99% | 실패 | 끝 2 cm 기준을 넘었는데 SUCCEEDED: 4단계와 같은 goal_checker.py:48 문제. 짧은 경로라 회전 두 번이 대부분 |
| 6 | astar_bin1 | SUCCEEDED, 끝 2 cm 이하; 옆 오차 RMSE 약 1 cm, 최대 약 2.5 cm 이하 | SUCCEEDED; A* 41점 1.38 m, NORMAL 0.9-7.4 s(v 최대 0.200) 뒤 APPROACH 16.5 s까지; SUCCEEDED 때 경로 끝에서 1.7 cm, 2 s 뒤 1.85 cm, 방향 2.7도; 옆 오차 RMSE 2.18 cm, 최대 4.08 cm | LiDAR 131.6 cm 이동(TF 128.9), 8.41도(TF 6.7), rms 3.5 cm, 맞은 점 78%(긴 이동이라 맞춤 약함) | 실패 | 끝은 2 cm 안이라 통 앞 정렬은 됨. 옆 오차는 0.20 m/s 곡선에서 4단계 Nav2(4.3-5.9 cm)와 같은 크기: 미션 기본 속도 0.20에서는 추종 기준을 못 맞춤 |

## 그래프

### 1단계 latency

![s1_latency.png](s1_latency.png)

### 2단계 spin_stop

![s2_01_spin_stop_cmd.png](s2_01_spin_stop_cmd.png)

### 2단계 straight_fwd

![s2_02_straight_fwd_cmd.png](s2_02_straight_fwd_cmd.png)

### 2단계 straight_back

![s2_03_straight_back_cmd.png](s2_03_straight_back_cmd.png)

### 2단계 replace

![s2_05_replace_cmd.png](s2_05_replace_cmd.png)

### 3단계 spin_p90_1

![20261210_104845_spin_s3a_spin_p90_1_cmd.png](20261210_104845_spin_s3a_spin_p90_1_cmd.png)

### 3단계 spin_p90_2

![20261210_105146_spin_s3a_spin_p90_2_cmd.png](20261210_105146_spin_s3a_spin_p90_2_cmd.png)

### 3단계 spin_p90_3

![20261210_105506_spin_s3a_spin_p90_3_cmd.png](20261210_105506_spin_s3a_spin_p90_3_cmd.png)

### 3단계 spin_m90_1

![20261210_105542_spin_s3a_spin_m90_1_cmd.png](20261210_105542_spin_s3a_spin_m90_1_cmd.png)

### 3단계 spin_m90_2

![20261210_105555_spin_s3a_spin_m90_2_cmd.png](20261210_105555_spin_s3a_spin_m90_2_cmd.png)

### 3단계 spin_m90_3

![20261210_105607_spin_s3a_spin_m90_3_cmd.png](20261210_105607_spin_s3a_spin_m90_3_cmd.png)

### 3단계 spin_p180_1

![20261210_105653_spin_s3a_spin_p180_1_cmd.png](20261210_105653_spin_s3a_spin_p180_1_cmd.png)

### 3단계 spin_m180_1

![20261210_105841_spin_s3a_spin_m180_1_cmd.png](20261210_105841_spin_s3a_spin_m180_1_cmd.png)

### 3단계 straight_p50_1

![20261210_105907_straight_s3b_straight_p50_1_cmd.png](20261210_105907_straight_s3b_straight_p50_1_cmd.png)

### 3단계 straight_p50_2

![20261210_110249_straight_s3b_straight_p50_2_cmd.png](20261210_110249_straight_s3b_straight_p50_2_cmd.png)

### 3단계 straight_m20_1

![20261210_110327_straight_s3b_straight_m20_1_cmd.png](20261210_110327_straight_s3b_straight_m20_1_cmd.png)

### 3단계 straight_p40_1

![20261210_110603_straight_s3b_straight_p40_1_cmd.png](20261210_110603_straight_s3b_straight_p40_1_cmd.png)

### 3단계 straight_m20_2

![20261210_110619_straight_s3b_straight_m20_2_cmd.png](20261210_110619_straight_s3b_straight_m20_2_cmd.png)

### 3단계 prep_spin_p180

![20261210_110919_spin_s3c_prep_spin_p180_cmd.png](20261210_110919_spin_s3c_prep_spin_p180_cmd.png)

### 3단계 prep_straight_p45

![20261210_110934_straight_s3c_prep_straight_p45_cmd.png](20261210_110934_straight_s3c_prep_straight_p45_cmd.png)

### 3단계 prep_spin_m180

![20261210_110951_spin_s3c_prep_spin_m180_cmd.png](20261210_110951_spin_s3c_prep_spin_m180_cmd.png)

### 3단계 line150_1

![20261210_111051_line_s3c_line150_1_xy.png](20261210_111051_line_s3c_line150_1_xy.png)

### 3단계 line150_1

![20261210_111051_line_s3c_line150_1_cmd.png](20261210_111051_line_s3c_line150_1_cmd.png)

### 3단계 ret2_spin_p180

![20261210_111241_spin_s3c_ret2_spin_p180_cmd.png](20261210_111241_spin_s3c_ret2_spin_p180_cmd.png)

### 3단계 ret2_straight

![20261210_111256_straight_s3c_ret2_straight_cmd.png](20261210_111256_straight_s3c_ret2_straight_cmd.png)

### 3단계 ret2_spin_m180

![20261210_111321_spin_s3c_ret2_spin_m180_cmd.png](20261210_111321_spin_s3c_ret2_spin_m180_cmd.png)

### 3단계 line150_2

![20261210_111337_line_s3c_line150_2_xy.png](20261210_111337_line_s3c_line150_2_xy.png)

### 3단계 line150_2

![20261210_111337_line_s3c_line150_2_cmd.png](20261210_111337_line_s3c_line150_2_cmd.png)

### 3단계 ret3_spin_p180

![20261210_111407_spin_s3c_ret3_spin_p180_cmd.png](20261210_111407_spin_s3c_ret3_spin_p180_cmd.png)

### 3단계 ret3_straight

![20261210_111422_straight_s3c_ret3_straight_cmd.png](20261210_111422_straight_s3c_ret3_straight_cmd.png)

### 3단계 ret3_spin_m180

![20261210_111447_spin_s3c_ret3_spin_m180_cmd.png](20261210_111447_spin_s3c_ret3_spin_m180_cmd.png)

### 3단계 line150_3

![20261210_111503_line_s3c_line150_3_xy.png](20261210_111503_line_s3c_line150_3_xy.png)

### 3단계 line150_3

![20261210_111503_line_s3c_line150_3_cmd.png](20261210_111503_line_s3c_line150_3_cmd.png)

### 3단계 line60_h90_1

![20261210_111805_line_s3d_line60_h90_1_xy.png](20261210_111805_line_s3d_line60_h90_1_xy.png)

### 3단계 line60_h90_1

![20261210_111805_line_s3d_line60_h90_1_cmd.png](20261210_111805_line_s3d_line60_h90_1_cmd.png)

### 3단계 lshape_1

![20261210_111942_lshape_s3e_lshape_1_xy.png](20261210_111942_lshape_s3e_lshape_1_xy.png)

### 3단계 lshape_1

![20261210_111942_lshape_s3e_lshape_1_cmd.png](20261210_111942_lshape_s3e_lshape_1_cmd.png)

### 3단계 prep_spin_p80

![20261210_112048_spin_s3e_prep_spin_p80_cmd.png](20261210_112048_spin_s3e_prep_spin_p80_cmd.png)

### 3단계 scurve_1

![20261210_112100_scurve_s3e_scurve_1_xy.png](20261210_112100_scurve_s3e_scurve_1_xy.png)

### 3단계 scurve_1

![20261210_112100_scurve_s3e_scurve_1_cmd.png](20261210_112100_scurve_s3e_scurve_1_cmd.png)

### 3단계 prep_spin_p116

![20261210_112227_spin_s3e_prep_spin_p116_cmd.png](20261210_112227_spin_s3e_prep_spin_p116_cmd.png)

### 3단계 scurve_2

![20261210_112240_scurve_s3e_scurve_2_xy.png](20261210_112240_scurve_s3e_scurve_2_xy.png)

### 3단계 scurve_2

![20261210_112240_scurve_s3e_scurve_2_cmd.png](20261210_112240_scurve_s3e_scurve_2_cmd.png)

### 3단계 nav_bin1_precise_1

![20261210_112812_nav_s3f_nav_bin1_precise_1_xy.png](20261210_112812_nav_s3f_nav_bin1_precise_1_xy.png)

### 3단계 nav_bin1_precise_1

![20261210_112812_nav_s3f_nav_bin1_precise_1_cmd.png](20261210_112812_nav_s3f_nav_bin1_precise_1_cmd.png)

### 3단계 reverse20_1

![20261210_112931_reverse_s3g_reverse20_1_xy.png](20261210_112931_reverse_s3g_reverse20_1_xy.png)

### 3단계 reverse20_1

![20261210_112931_reverse_s3g_reverse20_1_cmd.png](20261210_112931_reverse_s3g_reverse20_1_cmd.png)

### 4단계 v15_nav_start_1

![20261210_113425_nav_s4_v15_nav_start_1_xy.png](20261210_113425_nav_s4_v15_nav_start_1_xy.png)

### 4단계 v15_nav_start_1

![20261210_113425_nav_s4_v15_nav_start_1_cmd.png](20261210_113425_nav_s4_v15_nav_start_1_cmd.png)

### 4단계 v15_line150_1

![20261210_113459_line_s4_v15_line150_1_xy.png](20261210_113459_line_s4_v15_line150_1_xy.png)

### 4단계 v15_line150_1

![20261210_113459_line_s4_v15_line150_1_cmd.png](20261210_113459_line_s4_v15_line150_1_cmd.png)

### 4단계 v15_prep_spin_p180

![20261210_113646_spin_s4_v15_prep_spin_p180_cmd.png](20261210_113646_spin_s4_v15_prep_spin_p180_cmd.png)

### 4단계 v15_nav_start_2

![20261210_113700_nav_s4_v15_nav_start_2_xy.png](20261210_113700_nav_s4_v15_nav_start_2_xy.png)

### 4단계 v15_nav_start_2

![20261210_113700_nav_s4_v15_nav_start_2_cmd.png](20261210_113700_nav_s4_v15_nav_start_2_cmd.png)

### 4단계 v15_scurve_1

![20261210_113734_scurve_s4_v15_scurve_1_xy.png](20261210_113734_scurve_s4_v15_scurve_1_xy.png)

### 4단계 v15_scurve_1

![20261210_113734_scurve_s4_v15_scurve_1_cmd.png](20261210_113734_scurve_s4_v15_scurve_1_cmd.png)

### 4단계 v20_nav_start_1

![20261210_113858_nav_s4_v20_nav_start_1_xy.png](20261210_113858_nav_s4_v20_nav_start_1_xy.png)

### 4단계 v20_nav_start_1

![20261210_113858_nav_s4_v20_nav_start_1_cmd.png](20261210_113858_nav_s4_v20_nav_start_1_cmd.png)

### 4단계 v20_line150_1

![20261210_113931_line_s4_v20_line150_1_xy.png](20261210_113931_line_s4_v20_line150_1_xy.png)

### 4단계 v20_line150_1

![20261210_113931_line_s4_v20_line150_1_cmd.png](20261210_113931_line_s4_v20_line150_1_cmd.png)

### 4단계 v20_prep_spin_p180

![20261210_113946_spin_s4_v20_prep_spin_p180_cmd.png](20261210_113946_spin_s4_v20_prep_spin_p180_cmd.png)

### 4단계 v20_nav_start_2

![20261210_114000_nav_s4_v20_nav_start_2_xy.png](20261210_114000_nav_s4_v20_nav_start_2_xy.png)

### 4단계 v20_nav_start_2

![20261210_114000_nav_s4_v20_nav_start_2_cmd.png](20261210_114000_nav_s4_v20_nav_start_2_cmd.png)

### 4단계 v20_scurve_1

![20261210_114030_scurve_s4_v20_scurve_1_xy.png](20261210_114030_scurve_s4_v20_scurve_1_xy.png)

### 4단계 v20_scurve_1

![20261210_114030_scurve_s4_v20_scurve_1_cmd.png](20261210_114030_scurve_s4_v20_scurve_1_cmd.png)

### 5단계 prep_nav_start

![20261210_114525_nav_s5_prep_nav_start_xy.png](20261210_114525_nav_s5_prep_nav_start_xy.png)

### 5단계 prep_nav_start

![20261210_114525_nav_s5_prep_nav_start_cmd.png](20261210_114525_nav_s5_prep_nav_start_cmd.png)

### 5단계 box_line_1

![20261210_114654_line_s5_box_line_1_xy.png](20261210_114654_line_s5_box_line_1_xy.png)

### 5단계 box_line_1

![20261210_114654_line_s5_box_line_1_cmd.png](20261210_114654_line_s5_box_line_1_cmd.png)

### 5단계 ret_spin_p180

![20261210_114800_spin_s5_ret_spin_p180_cmd.png](20261210_114800_spin_s5_ret_spin_p180_cmd.png)

### 5단계 ret_nav_start

![20261210_114814_nav_s5_ret_nav_start_xy.png](20261210_114814_nav_s5_ret_nav_start_xy.png)

### 5단계 ret_nav_start

![20261210_114814_nav_s5_ret_nav_start_cmd.png](20261210_114814_nav_s5_ret_nav_start_cmd.png)

### 5단계 box_line_2

![20261210_114942_line_s5_box_line_2_xy.png](20261210_114942_line_s5_box_line_2_xy.png)

### 5단계 box_line_2

![20261210_114942_line_s5_box_line_2_cmd.png](20261210_114942_line_s5_box_line_2_cmd.png)

### 6단계 astar_to_start

![20261210_115410_astar_s6_astar_to_start_xy.png](20261210_115410_astar_s6_astar_to_start_xy.png)

### 6단계 astar_to_start

![20261210_115410_astar_s6_astar_to_start_cmd.png](20261210_115410_astar_s6_astar_to_start_cmd.png)

### 6단계 astar_to_start_2

![20261210_133432_astar_s6_astar_to_start_2_xy.png](20261210_133432_astar_s6_astar_to_start_2_xy.png)

### 6단계 astar_to_start_2

![20261210_133432_astar_s6_astar_to_start_2_cmd.png](20261210_133432_astar_s6_astar_to_start_2_cmd.png)

