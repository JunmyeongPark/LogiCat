# AprilTag 실물 검증 데이터 (2026-12-09)

로봇 손목 D435로 찍은 영상(640×480)입니다. 화면 오른쪽 절반을 가린 프레임은 `/detect`에 마스크를 씌운 상태로 저장한 것입니다.
원본 컬러, 뎁스(`depth.png`, mm 단위 16비트), 카메라 K 행렬은 `raw_dir`(`frames/<stamp>/`)에 있습니다.

- `range_frames.csv`: 인식 거리 시험 44프레임. 태그는 id 32 하나입니다.
  - `pose`: 팔 자세
  - `distance_m`: 카메라→태그 거리
  - `distance_source`: 거리를 어떻게 얻었는지. `PnP native`·`PnP 2x`는 그 프레임에서 잰 값이고, `est:`·`same stop`은 추정값입니다
  - `native_read`·`x2_read`: 원본과 2배 cubic 확대에서 읽혔는지
  - `*_px`: 태그 한 변의 픽셀 수
  - `note`: 못 읽은 이유
- `tape_frames.csv`: 줄자 정확도 시험과 그 밖의 프레임 46개.
  - `tape_*_body`: 몸통 중심 기준 줄자 값
  - `base_*`: `base_footprint` 좌표
  - `err_xy_m`·`z_err_m`: 수평 오차와 높이 오차
  - 라벨이 `stop_*`이면 거리 시험 정지 지점에서 두 번째로 찍은 프레임입니다
  - 라벨이 `unlabelled`인 15개는 오전에 서버를 시험하고 처음 측정을 시도할 때 찍은 것으로, 정답값이 없습니다
- 두 CSV 모두에 팔 각도와 카메라 자세 열이 있습니다.
  - `pose`: 팔 자세. `bin_look_pose` 또는 `wrist_up`. 라벨이 없는 프레임은 바닥으로 잰 기울기로 자세를 판정했습니다.
  - `jN_cmd_rad`: 보낸 관절 목표값입니다. 순서는 joint1~4, 단위 rad입니다.
  - `jN_meas_rad`: 그 자세에 도착한 직후 `/joint_states`에서 한 번 읽은 값입니다. 프레임마다 읽은 값이 아니라, 같은 자세의 프레임에는 같은 값이 들어 있습니다.
  - `cam_height_urdf_m`·`cam_pitch_down_urdf_deg`: URDF/TF로 계산한 카메라 높이와 아래로 기운 각도.
    - `bin_look_pose`는 실제 TF를 덤프한 값입니다(`tf_binlook.json`).
    - `wrist_up`은 그 값에서 link5를 joint4 축으로 −0.451 rad 돌려 계산했습니다. joint2·3의 차이(0.014 rad 이하)는 무시했습니다.
  - `cam_height_floor_m`·`cam_pitch_down_floor_deg`: 프레임마다 뎁스에서 바닥 평면을 맞춰 구한 **실제** 카메라 높이와 기울기입니다(`cam_pose.py`).
    - `floor_fit_ok=False`인 6장은 바닥 대신 함이나 벽을 잡은 것이라 쓰면 안 됩니다.
- `images/`: 컬러 영상 사본. 이름은 `<라벨>_<stamp>.jpg`입니다.

주의: 방 안 사람이 찍힌 프레임이 있습니다. 밖으로 공유하기 전에 확인하세요.
다시 만드는 방법은 [../../README.md](../../README.md)의 '다시 하기'를 보세요.
