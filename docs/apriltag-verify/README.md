# AprilTag 인식 실물 검증

함 태그(`tags.py`, `/detect`의 `detect_bins`)가 실제 로봇에서 어디까지, 얼마나 정확하게 읽히는지 확인한다. 새 검출기는 만들지 않았다.

## 결론 (2026-12-09)

| 항목 | 결과 |
|---|---|
| 카메라 기준 위치 | **정확하다.** 뎁스와 PnP가 4 mm 이내로 맞고, 반복 측정 편차는 1 mm 이하다 |
| 로봇 기준 수평 위치 | 줄자와 비교한 오차 **1.5 cm 이내** (34·50·71 cm) |
| 로봇 기준 높이 | **+5~18 cm 틀린다.** 실제 카메라가 URDF보다 약 7° 더 숙여져 있다. 거리가 멀수록 오차가 커진다 |
| 읽히는 거리, `bin_look_pose` [0, −1.0, 0.7, 0.3] | **0.36~0.91 m** (오른쪽 절반 마스크를 쓰면 0.49 m부터). 2배 확대해도 늘지 않는다 |
| 읽히는 거리, 손목 올림 [0, −1.0, 0.7, −0.15] | 원본 **0.82~1.65 m**. 2배 cubic 확대하면 **2.27 m까지**. 1.6 m를 넘으면 5번 중 3번만 읽힌다 |

![인식 거리](2026-12-09/range.png)

- **쓰는 방법 제안:** 멀리서는 손목 올림 자세로 함을 찾는다. 약 0.85 m 안으로 들어오면 `bin_look_pose`로 바꿔 위치를 다시 읽는다. 두 자세는 0.82~0.91 m에서 겹친다.
- **높이 오차의 원인:** 두 자세 모두 실제 카메라 기울기가 URDF보다 약 7° 더 아래였다(바닥 평면으로 측정). 시뮬에서 집기 높이가 2~3 cm 위로 나오는 현상과 방향과 크기가 맞는다. 그래서 joint2·3·4의 중력 처짐이나 유격일 가능성이 있다. 마운트가 틀어졌을 가능성도 남아 있다. 이 둘을 구별하는 시험은 아직 하지 않았다.
- **팀원 영역에서 고칠 것 7가지**(카메라 pitch, 바닥 맞추기가 실패하면 태그도 버리는 문제, jaw 마스크, 바퀴 방향 등)는 [report.md 6절](2026-12-09/report.md#6-발견한-문제-팀원-담당-영역)에 있다.
- 자세한 수치·표·그래프: [2026-12-09/report.md](2026-12-09/report.md)
- 프레임별 데이터(영상, 거리, 원본·2배 확대 인식 여부, 팔 관절값, 카메라 자세): [2026-12-09/data/](2026-12-09/data/README.md)

## 조건

- TurtleBot3 Waffle과 OpenMANIPULATOR-X, 손목에 단 D435(640×480). bringup은 `robot:=team`, `camera:=true`로 띄웠다.
- 태그는 tag36h11, id 30·31·32. 검은 사각형이 48 mm다(`project3-apriltag-A4.pdf`를 100%로 인쇄). 함 안쪽 뒷벽에 붙였고, 중심 높이는 100 mm다.
- `/detect` 실행 명령:

  ```bash
  ros2 run logicat_perception detect_server --ros-args -p tag_size:=0.048 \
    -p jaw_mask:=<right_half_mask.png> -p min_plane_inliers:=0.0 -p min_camera_height:=0.0 -p save_dir:=<날짜 폴더>
  ```

  - 물체를 쥐면 화면 오른쪽 절반이 가려진다. 그래서 오른쪽 절반을 가린 마스크로 시험했다.
  - 바닥 평면 기준을 0으로 끈 이유: 바닥 맞추기가 실패하면 `/detect`가 태그 결과까지 버리기 때문이다.
- **Pi에서만 임시로** `wheels_reversed`를 `false`로 바꿔서 주행했다(`turtlebot3_manipulation_system.ros2_control.xacro`). 커밋하지 않았다. Pi에서 `git pull` 하기 전에 되돌려야 한다.
- 줄자 기준점은 로봇 몸통 중심이다. 바퀴축 중심보다 6.4 cm 뒤에 있다.

## 다시 하기

스크립트는 [`tools/apriltag_verify/`](../../tools/apriltag_verify/)에 있다. 작업 폴더(예: `~/apriltag_verify`)에 복사해서 그 폴더 안에서 실행한다. `/detect`의 `save_dir`은 `<작업 폴더>/<날짜>`로 준다. `range_table.py`와 `build_*.py`에는 날짜 `2026-12-09`가 코드에 들어 있으니, 다른 날짜로 할 때는 그 부분을 고친다.

```bash
# 측정 (bringup·/detect 실행 중, ROS 환경 변수 설정 후)
bash pose.sh look                                       # 팔: bin_look_pose (up = 손목 올림)
python3 tag_check.py --label c50_l10 --tape 0.50 0.10   # 줄자 비교 (몸통 중심 기준 앞·왼쪽 m)
python3 stop_measure.py --label s0 --shots 2            # 라이다 벽·뎁스 평면 교차 확인
bash approach.sh 1.4                                    # 태그 쪽으로 방향을 틀며 20 cm씩 접근 (최대 1.4 m)

# 정리
python3 range_table.py > range_raw.csv                  # 원본·2배 확대로 다시 검출
python3 build_dataset.py && python3 build_tape_set.py && python3 annotate.py
python3 range_chart.py                                  # range.png
```

- 로봇이 움직이는 것은 `move.py`(`--fwd`·`--back`·`--turn`)와 `pose.sh`뿐이다.
  - 앞쪽 라이다에 0.20 m 안으로 무언가 잡히면 멈춘다.
  - 0.30 m 안에 무언가 있으면 회전하지 않는다.
  - 후진은 뒤쪽 라이다가 비어 있을 때만 한다.
