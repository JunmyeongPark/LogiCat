# apriltag_verify

함 AprilTag 실물 검증(2026-12-09)에 쓴 스크립트다. 결과와 사용법은 [docs/apriltag-verify](../../docs/apriltag-verify/README.md)에 있다.

모두 PC에서 실행한다. 실행 전에 ROS 환경 변수를 설정하고, bringup과 `/detect`를 띄워 둔다. 이 폴더를 작업 폴더로 복사해서 그 안에서 실행한다.

| 파일 | 하는 일 | 로봇을 움직이나 |
|---|---|---|
| `tag_check.py` | `/detect`를 한 번 부르고, 태그 위치를 TF로 `base_footprint` 좌표로 바꿔 줄자 값(몸통 중심 기준)과 비교한다. 결과는 `results.csv` | 아니오 |
| `stop_measure.py` | 라이다 30회 스캔의 중앙값으로 벽을 맞추고, 뎁스로 구한 함 뒷벽 평면과 태그 위치를 비교한다. 결과는 `stops.csv` | 아니오 |
| `drive_capture.py` | `move.py`가 쓰는 주행 클래스(`Driver`): `/cmd_vel`, odom 폐루프, 라이다 정지 | 예 |
| `move.py` | `--fwd`·`--back`·`--turn`으로 조금씩 움직인다. 앞쪽 라이다 0.20 m 안에 무언가 있으면 멈추고, 0.30 m 안에 무언가 있으면 회전하지 않는다. 후진은 뒤쪽 라이다가 비어 있을 때만 한다 | 예 |
| `pose.sh` | 팔을 `look`(`bin_look_pose` [0, −1.0, 0.7, 0.3]) 또는 `up`(손목 올림 [0, −1.0, 0.7, −0.15])으로 옮긴다 | 예 (팔) |
| `approach.sh` | 정지 지점마다 두 자세로 측정하고, 태그를 화면 왼쪽 약 15°에 맞춘 뒤 20 cm씩 전진한다. 인자는 최대 주행 거리(m) | 예 |
| `front_range.py` | 앞쪽 라이다 거리(30회 중앙값)를 출력한다 | 아니오 |
| `wall_angle.py` | 앞 벽까지의 거리와 법선 각도(30회 중앙값)를 출력한다 | 아니오 |
| `far_check.py` | 저장된 프레임을 2배 cubic으로 키워 검출하고, PnP 거리와 각도를 출력한다 | 아니오 |
| `range_table.py` | 저장된 프레임 전체를 원본과 2배 확대로 다시 검출한다. 출력은 `range_raw.csv` | 아니오 |
| `build_dataset.py`·`build_tape_set.py` | 프레임을 `dataset/`(영상 사본과 CSV)로 정리한다 | 아니오 |
| `cam_pose.py` | 카메라 자세를 계산한다. URDF 값(`tf_binlook.json`에서 joint4만 돌려 계산)과 프레임마다 뎁스로 맞춘 바닥 평면 값을 함께 낸다 | 아니오 |
| `annotate.py` | 데이터셋 CSV에 팔 관절 목표값·측정값과 카메라 자세 열을 붙인다 | 아니오 |
| `range_chart.py` | 인식 거리 그래프 `range.png`를 그린다 | 아니오 |
| `right_half_mask.png` | `/detect`의 `jaw_mask`용 마스크. 화면 오른쪽 절반(x ≥ 320)을 가린다 | — |
| `tf_binlook.json` | `bin_look_pose`에서 덤프한 TF(`base_footprint` 기준) | — |
