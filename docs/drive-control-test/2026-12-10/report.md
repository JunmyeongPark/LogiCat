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

직선·S자는 0.20 m/s까지 기준 안이다(v20_line150_1의 최대 3.4 cm는 멈춘 뒤 AMCL이 TF를 민 값). Nav2 경로(nav)는 0.08에서만 기준 안이고 0.15·0.20에서 최대 4~6 cm다. scurve_1은 시작부터 38° 어긋난 시험 경로 탓. reverse는 TF 기준으로는 작지만 TF 자체가 틀렸다(위 그래프).

## 시험별 결과

| 단계 | 시험 | 기대 | 결과 | 눈으로 확인 | 통과 | 메모 |
|---|---|---|---|---|---|---|
| 1 | latency | odom/imu/TF age < 50 ms, scan ~100 ms, clock offset < 0.1 s | odom/imu/TF 50 Hz mean 3.8 ms p95 6.6 ms max 18 ms; scan 10 Hz mean 104 ms; chrony RMS 0.48 ms | - | yes | scan age = LiDAR stamps start of rotation |
| 2 | spin_noTF | - | no TF map->base_footprint; nothing sent | wheels did not move | n/a | localize was not running; restarted in background |
| 2 | spin_stop | w>0, never ends with wheels lifted, STOP -> CANCELED + zero | w 0..+0.6, /cmd_vel = /cmd_vel_smoothed, CANCELED 'stopped by goal', zero cmd | left wheel back, right forward (CCW) | yes |  |
| 2 | straight_fwd | v>0, ends SUCCEEDED | SUCCEEDED, v max 0.075 (decel zone 0.40 m), wheel odom +0.308 m | both wheels forward | yes | wheels_reversed=false confirmed |
| 2 | straight_back | v<0 | v min -0.029, wheel odom -0.43 m, not finished -> tool STOP after 15 s | both wheels backward | yes | did not finish: lidar sees no motion, AMCL pulls map pose forward (+0.40 m); floor run must compare with tape; collision_monitor approach (TTC 1.2 s) active during the whole run (logs/collision_monitor_events.txt), so /cmd_vel was slower than control asked; cmd_vel_smoothed not recorded in this run |
| 2 | estop | CANCELED estop, wheels stop at once | zero /cmd_vel 50 ms after estop (2 in-flight cmds), wheels < 0.05 rad/s at 140 ms, CANCELED 'estop' | - | yes |  |
| 2 | replace | old CANCELED + new RUNNING both on /track/status | goal1 CANCELED 'replaced by goal', goal2 RUNNING then CANCELED by STOP; w + -> - -> 0 | - | yes | collision_monitor approach for 0.12 s at 1.5 s cut w 0.6 -> 0.3 (something near the lifted robot); not a control fault |
| 2 | empty_path | FAILED 103, no motion | FAILED 103 'empty path', 0 cmd_vel messages | - | yes |  |
| 3 | start_alignment | scan on walls: median <= 2.5 cm | AMCL (0.631, 0.552, 1.3 deg): median 5.1 cm, 48% within 5 cm | - | no | robot not at (0.55,0.55); scan grid search best (0.65-0.70, 0.62-0.67, -1 deg); a duplicate localize of mine ran ~30 s alongside the user's |
| 3 | start_after_initialpose | median <= 2.5 cm | AMCL (0.663, 0.644, -1.6 deg): median 2.2 cm, p90 3.0 cm, 97% within 5 cm | - | yes | x uncertain by a few cm (0.65-0.70 fit equally) |
| 3 | spin_p90_1 | SUCCEEDED, angle error <= 0.03 rad (TF) | SUCCEEDED; at end status turned 1.5418 rad (err 0.029); settled (tf2_echo few s later) 86.36 deg from -2.9 = 1.558 rad (err 0.013 rad) | no tape measurement | yes | control stops as soon as error < spin_tolerance, so the end-status angle sits at the tolerance edge; robot coasts ~1 deg after. bag missing (ros2 bag needs --topics); fixed in run_test.sh |
| 3 | spin_p90_2 | SUCCEEDED, angle error <= 0.03 rad (TF) | SUCCEEDED; at end status turned 1.5422 rad (err 0.029); after 2 s settle 1.5358 (err 0.035); centre drift 1.7 cm | lidar scan match (16x16 still scans): turned 1.5602 rad = 89.39 deg (err 0.011 rad), std 0.19 deg | yes (lidar) | TF after 2 s settle said 1.5358 (err 0.035): after the stop TF yaw overshot +1.6 deg then fell back 1.7 deg in 1.5 s while the robot stood still; the scans say the real turn was 89.4 deg. bag ok |
| 3 | spin_p90_3 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status 1.5420 (err 0.029); TF after 2 s 1.5555 (err 0.015) | lidar scan match: 1.5786 rad = 90.45 deg (err +0.008 rad), std 0.55 deg, fit rms 1.4 cm, inliers 88% | yes | bag ok |
| 3 | spin_m90_1 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status -1.5427 (err 0.028); TF after 2 s -1.5416 (err 0.029) | lidar scan match: -1.5453 rad = -88.54 deg (err 0.025 rad, under-turn), std 0.68 deg, fit rms 1.41 cm, inliers 87% | yes | bag ok |
| 3 | spin_m90_2 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status -1.5439 (err 0.027); TF after 2 s -1.5722 (err 0.001) | lidar scan match: -1.5496 rad = -88.79 deg (err 0.021 rad, under-turn), std 0.44 deg, fit rms 1.42 cm, inliers 88% | yes | bag ok |
| 3 | spin_m90_3 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status -1.5422 (err 0.029); TF after 2 s -1.5659 (err 0.005) | lidar scan match: -1.5416 rad = -88.33 deg (err 0.029 rad, under-turn), std 0.27 deg, fit rms 0.85 cm, inliers 97% | yes | bag ok |
| 3 | spin_p180_1 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status 3.1138 (err 0.028); TF after 2 s 3.1209 (err 0.021); centre drift 5 cm | lidar scan match: 3.1013 rad = 177.69 deg (err 0.040 rad, under-turn), std 0.27 deg, fit rms 0.75 cm, inliers 96% | no (lidar) | first over 0.03 by lidar; series stopped here as agreed. lidar net over p90_2..p180_1 = +91.9 deg vs TF (AMCL-anchored) net +89.9 deg |
| 3 | spin_m180_1 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; at end status -3.1136 (err 0.028); TF after 2 s -3.1186 (err 0.023); centre drift 4 cm | lidar scan match: -3.1145 rad = -178.45 deg (err 0.027), std 0.49 deg, inliers 89% | yes (lidar) | extra -pi run, sent only to face east |
| 3 | straight_p50_1 | distance err <= 1 cm, heading kept | SUCCEEDED, TF moved 0.497 m at end; but heading went +1.5 -> -13.3 deg (TF), lateral_error max 2.9 cm | IMU gyro and lidar scan match both say the robot turned RIGHT ~14 deg; wheel odom says LEFT +32 deg (control commanded w up to +0.257 to correct); lidar scan match with a 0.5 m start guess: turned -14.44 deg, LiDAR moved 38.2 cm (fit rms 0.85 cm, 99% inliers) vs TF 48.5 cm after settle: AMCL kept ~10 cm of the wheel slip | no | user: the robot hit another obstacle (not stopped by collision_monitor). from 4.8 s (v 0.05) the robot yawed right ~0.1 rad/s while the wheels turned it left: ~46 deg wheel-vs-body mismatch = wheel slip or drag on something; lidar shift (16.8 cm) is wrong here: ICP needs a translation start guess for long moves |
| 3 | restart_after_collision | scan on walls median <= 2.5 cm | see summary.txt | user confirmed: ~52 cm from west wall, facing east | yes | two poses fit equally: (0.60,0.88,2) and (1.80,1.12,182); arena is 180-deg rotation-symmetric about (1.2,1.0) so a lost AMCL can lock onto the mirror pose |
| 3 | straight_p50_2 | distance err <= 1 cm, heading kept | SUCCEEDED; TF 0.496 m, turned 0.003 rad; wheel odom 0.498 m; lateral_error max 0.47 cm; v max 0.10 | lidar scan match: LiDAR moved 49.5 cm (err 0.5 cm), turned 0.10 deg, fit rms 1.1 cm, inliers 98% | yes | path cleared by user after the collision |
| 3 | straight_m20_1 | distance err <= 1 cm, heading kept | SUCCEEDED after 8.6 s at -0.05 m/s; TF said 0.196 m at the end (then crept forward to 0.152 m); wheel odom 0.426 m | lidar scan match: LiDAR moved 37.9 cm back (err 17.9 cm), turned -0.49 deg, fit rms 0.87 cm, inliers 96% | no | AMCL pulled the pose forward while reversing: map->odom x grew 0.097 -> 0.373 m during the run while odom_imu followed the wheels back 0.41 m. control trusts TF so it reversed ~18 cm too far. same pattern as stage 2 (wheels lifted). AMCL: DifferentialMotionModel alpha 0.2, likelihood_field, update_min_d 0, 4 Hz |
| 3 | reloc_after_reverse | scan on walls median <= 2.5 cm | AMCL had stayed at x 0.856 (15 cm off) while standing still; after reset (0.707, 0.864, 1.2 deg) median 2.1 cm, 98% within 5 cm | - | yes | AMCL did not pull itself back while still: x is weakly constrained here; candidate cause sigma_hit 0.2 m (wide likelihood field on a 5 cm map) with z_rand 0.5 - to check, not changed |
| 3 | straight_p40_1 | distance err <= 1 cm, heading kept | SUCCEEDED; TF 0.406 m, turned 0.003 rad; wheel odom 0.415 m; lateral_error max 0.46 cm | lidar scan match: LiDAR moved 41.7 cm (err 1.7 cm), turned 0.24 deg, inliers 97% | borderline | 0.4 instead of 0.5 to stay inside the cleared floor; went 1.7 cm too far by lidar (0.5 m run: 0.5 cm) |
| 3 | straight_m20_2 | distance err <= 1 cm | did not finish: tool STOP at 6 s, TF said 0.184 m back; wheel odom 0.298 m | lidar scan match: LiDAR moved 26.5 cm back while TF said 18.4 cm, turned 0.31 deg, inliers 97% | no | reproduced: AMCL pulled the pose forward again while reversing (map->odom x +0.131 m in this run); TF under-reports reverse travel by ~30-50% |
| 3 | prep_spin_p180 | as 3a/3b | SUCCEEDED; TF after 2 s 3.1022 rad | lidar turn 177.22 deg (err 0.048 rad, under-turn), inliers 95% | no (lidar) | move to the 3c start (0.40, 0.86) facing east |
| 3 | prep_straight_p45 | as 3a/3b | SUCCEEDED; TF moved 0.441 m | LiDAR moved 42.1 cm (err -2.9 cm), turned 0.33 deg, inliers 98% | no | move to the 3c start (0.40, 0.86) facing east |
| 3 | prep_spin_m180 | as 3a/3b | SUCCEEDED; TF after 2 s -3.1339 rad | lidar turn 182.18 deg (err 0.038 rad, under-turn), inliers 84% | no (lidar) | move to the 3c start (0.40, 0.86) facing east |
| 3 | line150_1 | SUCCEEDED, end within 0.25 m / 0.25 rad; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; stopped 23.4 cm before the path end (inside the 0.25 m NORMAL tolerance), TF moved 1.250 m; lateral (TF vs path) RMSE 0.51 cm, max 1.38 cm; v max 0.080, w within +-0.10; TF age max 45 ms | lidar scan match: LiDAR moved 124.3 cm (TF 126.6 after settle), turned 2.96 deg (TF 0.1 deg), fit rms 2.3 cm, inliers 80% (weaker fit over a long move) | yes | path tracking passes the 0.81 / 2.23 cm reference; the 3 deg lidar-vs-TF heading gap is not explained yet |
| 3 | ret2_spin_p180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 3.1078 rad | lidar turn -183.77 deg = 176.23 deg magnitude (err 0.066 rad, under-turn), rms 1.92 cm, inliers 83% | no (lidar) | return to the 3c start |
| 3 | ret2_straight | distance err <= 1 cm | SUCCEEDED; TF moved 1.223 m (asked 1.219) | LiDAR moved 116.6 cm (err -5.3 cm), turned 0.25 deg, rms 0.92 cm, inliers 92% | no | return to the 3c start |
| 3 | ret2_spin_m180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s -3.1093 rad | lidar turn 182.93 deg = 177.07 deg magnitude (err 0.051 rad, under-turn), rms 1.31 cm, inliers 84% | no (lidar) | return to the 3c start |
| 3 | line150_2 | SUCCEEDED, end within 0.25 m / 0.25 rad; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.58 cm, max 1.03 cm, stopped 25.99 cm before the path end; TF moved 1.240 m, turned 0.0453 rad | LiDAR moved 123.5 cm, turned 4.38 deg, rms 1.95 cm, inliers 79% | yes | 3c repeat round |
| 3 | ret3_spin_p180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 3.1029 rad | lidar turn 175.96 deg = 175.96 deg magnitude (err 0.070 rad, under-turn), rms 2.02 cm, inliers 81% | no (lidar) | return to the 3c start |
| 3 | ret3_straight | distance err <= 1 cm | SUCCEEDED; TF moved 1.299 m (asked 1.309) | LiDAR moved 124.2 cm (err -6.7 cm), turned 3.14 deg, rms 2.01 cm, inliers 89% | no | return to the 3c start |
| 3 | ret3_spin_m180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s -3.1149 rad | lidar turn -175.30 deg = 175.30 deg magnitude (err 0.082 rad, under-turn), rms 1.27 cm, inliers 84% | no (lidar) | return to the 3c start |
| 3 | line150_3 | SUCCEEDED, end within 0.25 m / 0.25 rad; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.69 cm, max 2.50 cm, stopped 25.01 cm before the path end; TF moved 1.251 m, turned 0.0748 rad | LiDAR moved 120.3 cm, turned 4.74 deg, rms 1.91 cm, inliers 80% | yes | 3c repeat round |
| 3 | abs_heading_check | - | TF (1.774, 0.916, 10.16 deg); map fit (1.814, 0.946, 12.01 deg, std 0.23) | - | info | AMCL absolute heading off ~1.9 deg and position ~5 cm here; lidar scan-to-scan, TF and scan-to-map disagree by 2-4 deg over 180 deg turns, so the 0.03 rad spin criterion is at the edge of what these tools can confirm |
| 3 | line60_h90_1 | turn in place first (carrot > 45 deg), go when within 8 deg; SUCCEEDED | SUCCEEDED; turned in place at w 0.80 (rotate_w) for 2.05 s, moved only 1.6 cm while turning; v started at heading 88.9 deg (path 100.1, carrot inside 8 deg); then lateral RMSE 0.46 cm, max 1.89 cm; stopped 23 cm before the end | lidar scan match: turned 85.63 deg (TF 89.3), LiDAR moved 29.6 cm, rms 2.3 cm, inliers 83% | yes | /track/status mode stays NORMAL(1) during the start turn: the turn is a TURN state inside NORMAL (lateral_controller.py:132), not mode SPIN; user expected a wall ~0.7 m north, real clearance was enough |
| 3 | lshape_1 | SUCCEEDED, no 106; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.76 cm, max 2.46 cm; stopped 23 cm before the end; v 0..0.080, w up to 0.86 (turn in place at the corner); error codes 0 only | lidar scan match: turned 91.24 deg (TF 92.2), LiDAR moved 44.9 cm, rms 1.0 cm, inliers 89% | yes | max 2.46 cm is above the 2.23 cm reference but inside ~2.5 |
| 3 | prep_spin_p80 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 1.3758 rad (err 0.024) | lidar turn 79.48 deg = 1.3872 rad (err 0.013), inliers ok | yes | turn to face south for the S-curve |
| 3 | scurve_1 | SUCCEEDED, no 106; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 1.58 cm, max 3.10 cm; stopped 27 cm before the end; v 0..0.080, w -0.58..0.79; error codes 0 only | lidar scan match: turned 26.81 deg (TF 27.1), LiDAR moved 53.4 cm, rms 1.1 cm, inliers 95% | no | the path starts 38 deg off the robot heading (sine slope 2 pi A / L), the 3.1 cm max is at 0.1 m; after 0.3 m the error stays within about +-1.2 cm. path is also sharp: min radius = L^2/(4 pi^2 A) = 0.16 m with lookahead L_d 0.12 m; pure pursuit cuts such bends. a gentler S (A 0.05 or L 1.2) would tell if it is the path or the controller |
| 3 | prep_spin_p116 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 2.0080 rad (err 0.022) | lidar turn 114.80 deg = 2.0036 rad (err 0.026), std 0.72 deg | yes | my sign mistake: -63 deg + 116 = 52 deg (north-east), not west; the S-curve then ran north-east through open floor |
| 3 | scurve_2 | SUCCEEDED, no 106; lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.77 cm, max 1.36 cm; stopped 25 cm before the end; v 0..0.080, w -0.40..0.21; error codes 0 only | lidar scan match: turned 10.26 deg (TF 8.4), LiDAR moved 57.6 cm (TF 57.7), rms 0.5 cm, inliers 99% | yes | ran north-east from (1.33, 0.97) instead of west (see prep_spin_p116); user saw an extra clockwise turn after the stop: in the last 0.3 s control turned in place at w -0.40 (align_w) to bring the heading inside the 0.25 rad NORMAL goal tolerance (73 -> 66 deg, path end 52 deg), sent SUCCEEDED, and the wheels kept turning ~0.3 s after the zero command (wheel w -0.397 at +0.15 s, -0.218 at +0.30 s): about 5 deg of coast after SUCCEEDED |
| 3 | nav_bin1_precise_1 | NORMAL -> APPROACH at 0.30 m; SUCCEEDED with end <= 2 cm, yaw <= 0.05 rad; no 106 | SUCCEEDED; NORMAL until 20.7 s, APPROACH 20.7-28.5 s; at SUCCEEDED (1.790, 1.001, 2.5 deg) = 1.0 cm / 0.044 rad; after 2 s settle (1.793, 0.981, -0.4 deg) = 2.0 cm / 0.007 rad; lateral RMSE 0.74 cm, max 2.17 cm; v max 0.080 | lidar scan match: turned -67.0 deg (TF -65.2), moved 58.9 cm start to end (TF 57.1), rms 2.7 cm, inliers 83% | yes | first Nav2-planned path; position moved 1.9 cm after SUCCEEDED (coast / AMCL), at the 2 cm limit |
| 3 | reverse20_1 | REVERSE SUCCEEDED; real travel 0.20 m +- 2 cm | SUCCEEDED by TF: moved 0.180 m at end, 0.166 m after settle; lateral RMSE 0.16 cm, max 0.50 cm; v -0.050, mode 3 only | lidar scan match: moved 34.5 cm backward (wheels 37.4 cm), turned -0.74 deg, rms 1.9 cm, inliers 93% | no | same as STRAIGHT -0.20 twice: AMCL pulls the pose forward while reversing, TF counts about half the real travel, so control overshoots: 34.5 cm real for a 20 cm goal. AMCL now 15-20 cm off; relocalize before the next run |
| 3 | reloc_after_reverse3 | scan on walls median <= 2.5 cm | TF (1.531, 0.945, -0.8 deg) -> (1.474, 0.944, -4.8 deg), shift 6.0 cm; median 2.1 cm, p90 2.9 cm, 99% within 5 cm | - | yes | after the reverse run TF had crept back from 1.62 to 1.53; real x from LiDAR 1.795 - 0.345 = 1.45 |
| 4 | v15_nav_start_1 | SUCCEEDED, end <= 2 cm / 0.05 rad, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED, NORMAL 0-9.6 s then APPROACH to 26 s; but stopped at (0.498, 0.909): 6.6 cm from the path end; lateral RMSE 2.44 cm, max 5.48 cm | lidar scan match did not converge (inliers < 60 %, 1 m move with a loop) | no | control finding: goal_checker.position_reached also accepts 'nearest index is the last point' with no distance limit, so a robot passing 6 cm beside the end is SUCCEEDED even with precise_end (goal_checker.py:48). Nav2 goal tolerance 0.25 also moved the path end 4 cm from the asked goal. tracking error at 0.15 is 2-3x the 0.08 runs (nav at 0.08: RMSE 0.74, max 2.17) |
| 4 | v15_line150_1 | as 3c: SUCCEEDED, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; stopped 24.5 cm before the end; lateral RMSE 0.50 cm, max 1.55 cm (3c at 0.08: 0.51-0.69 / 1.03-2.50) | lidar scan match: moved 126.3 cm (TF 125.5), turned -2.14 deg (TF -0.1), rms 2.2 cm, inliers 79% | yes | straight line is as good at 0.15 as at 0.08 |
| 4 | v15_nav_start_2 | Nav2 path | Nav2 error 208 'no valid path found'; nothing sent | - | n/a | robot 0.5 m in front of the middle bin facing it; Smac lattice (no reverse) found no way to turn around there. the batch stopped here |
| 4 | v15_prep_spin_p180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 3.0982 rad (err 0.043) | lidar turn 176.66 deg (err 0.058 rad, under-turn), inliers 82% | no (lidar) | added after Nav2 error 208; same 180-deg under-turn as stage 3 |
| 4 | v15_nav_start_2 | SUCCEEDED, end <= 2 cm / 0.05 rad, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED (NORMAL then APPROACH) at (0.459, 0.912, 2.8 deg) = 4.0 cm from the path end; lateral RMSE 1.53 cm, max 5.32 cm; after the stop the wheels stood still but TF slid 3.8 cm east in 2 s (AMCL) | no bag: the tag was reused from the failed 208 attempt, ros2 bag refused the existing folder (run_test.sh now refuses a reused tag) | no | same as v15_nav_start_1: lateral error 2x the 0.08 run, SUCCEEDED while 4 cm from the end (goal_checker.py:48) |
| 4 | v15_scurve_1 | as 3e: SUCCEEDED, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.34 cm, max 0.54 cm; stopped 25 cm before the end | lidar scan match: moved 57.4 cm (TF 57.6), turned 13.47 deg (TF 11.1), rms 1.3 cm, inliers 95% | yes | gentle S is fine at 0.15 (0.08: 0.77 / 1.36) |
| 4 | v20_nav_start_1 | SUCCEEDED, end <= 2 cm / 0.05 rad, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED at 6.7 cm from the path end; lateral RMSE 2.05 cm, max 4.33 cm; v max 0.196, |w| max 1.27, wheel speed at the 0.23 limit | lidar scan match: moved 54.1 cm (TF 57.2), turned -13.79 deg (TF -16.2), rms 1.1 cm, inliers 90% | no | same end-check problem as 0.15 |
| 4 | v20_line150_1 | as 3c: SUCCEEDED, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; stopped 24.7 cm before the end; lateral RMSE 0.83 cm, max 3.42 cm; v 0.200, wheel speed 0.230 (limit) | lidar scan match: moved 126.4 cm (TF 128.2 after settle), turned 0.63 deg, rms 3.2 cm, inliers 77% | yes | the 3.4 cm max is at the last 0.1 s, after the stop: TF slid (1.785, 0.884) -> (1.813, 0.857) in the 2 s settle with the wheels still (AMCL); while driving the error stayed under 0.7 cm (status lateral_error max 0.69 cm) |
| 4 | v20_prep_spin_p180 | SUCCEEDED, angle error <= 0.03 rad | SUCCEEDED; TF after 2 s 3.1017 rad (err 0.040) | lidar turn 177.97 deg (err 0.036 rad, under-turn), inliers 84% | no (lidar) | spin speed does not depend on v_normal (|w| 0.60 both) |
| 4 | v20_nav_start_2 | SUCCEEDED, end <= 2 cm / 0.05 rad, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED at 5.8 cm from the path end; lateral RMSE 1.87 cm, max 5.92 cm; wheel speed at the 0.23 limit | lidar scan match: moved 132.1 cm (TF 127.9), turned -178.05 deg (TF -176.8), rms 1.8 cm, inliers 86% | no | same end-check problem as 0.15 |
| 4 | v20_scurve_1 | as 3e: SUCCEEDED, lateral RMSE <= ~1 cm, max <= ~2.5 cm | SUCCEEDED; lateral RMSE 0.16 cm, max 0.44 cm; v 0.200, wheel speed 0.230 (limit: v and w scaled down together) | lidar scan match: moved 58.1 cm (TF 58.7), turned 11.88 deg (TF 11.6), rms 1.3 cm, inliers 95% | yes |  |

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

