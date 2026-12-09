# tools

LogiCat 개발·시험·데이터 처리용 스크립트를 모아 둔 폴더다. ROS 패키지가 아니며, 대부분 직접 실행한다.

## 작성 규칙

- 파일이나 폴더마다 한 줄씩 적는다. 줄 형식: `| 이름 | 작성자 | 설명 |`.
- **자기가 올린 줄만 채우거나 고친다.** 설명이 빈 줄은 작성자가 채운다.
- 설명은 한두 문장으로 쓴다. 무엇인지, 결론이 있으면 결론을, 자세한 내용은 어디에 있는지 적는다.
- 새 파일을 올리면 같은 커밋에서 이 표에 줄을 추가한다. 작성자는 그 파일을 처음 올린 사람이다.
- 실행 위치(PC 또는 Pi)와 사용법 문서가 따로 있으면 설명에 함께 적는다.

## 목록

| 이름 | 작성자 | 설명 |
|---|---|---|
| [`apriltag_verify/`](apriltag_verify/) | pizzaafterhangover | AprilTag 검증 도구. 줄자 비교(`tag_check.py`), 라이다·뎁스 교차 확인(`stop_measure.py`), 주행·팔 자세(`move.py`, `pose.sh`, `approach.sh`), 원본·2배 확대 재검출(`range_table.py`), 카메라 자세(`cam_pose.py`), 그래프(`range_chart.py`). 사용법은 `docs/apriltag-verify/README.md` |
| [`arena_from_layout.py`](arena_from_layout.py) | Jourmain |  |
| [`arm_homing.py`](arm_homing.py) | Jourmain |  |
| [`arm_pair.py`](arm_pair.py) | Jourmain |  |
| [`arm_torque.py`](arm_torque.py) | Jourmain |  |
| [`bake_scan_floor.py`](bake_scan_floor.py) | Jourmain |  |
| [`bottle_asset_from_photos.py`](bottle_asset_from_photos.py) | Jourmain |  |
| [`calibrate_zero.py`](calibrate_zero.py) | Jourmain |  |
| [`camera_pose.py`](camera_pose.py) | Jourmain |  |
| [`can_asset_from_video.py`](can_asset_from_video.py) | Jourmain |  |
| [`carton_asset_from_video.py`](carton_asset_from_video.py) | Jourmain |  |
| [`compare_vlm_weights.py`](compare_vlm_weights.py) | Jourmain |  |
| [`dev/`](dev/) | WindForce08 |  |
| [`export_urdf.py`](export_urdf.py) | Jourmain |  |
| [`floor_objects.py`](floor_objects.py) | Jourmain |  |
| [`gpu_h264`](gpu_h264) | Jourmain |  |
| [`gpu_inputs`](gpu_inputs) | Jourmain |  |
| [`gripper_report.py`](gripper_report.py) | pizzaafterhangover | (PC) `gripper_sweep.py` 회차 결과로 리포트와 그래프를 만든다 |
| [`gripper_sweep.py`](gripper_sweep.py) | pizzaafterhangover | (Pi) 그리퍼 Goal Current를 단계별로 올려 가며 열기·닫기·전류 기록·판정을 한다. `docs/gripper-grasp-test` 참고 |
| [`install_teleop_commands.sh`](install_teleop_commands.sh) | Jourmain |  |
| [`isaac_env.bash`](isaac_env.bash) | Jourmain |  |
| [`lyrical_env.bash`](lyrical_env.bash) | Jourmain |  |
| [`make_jaw_mask.py`](make_jaw_mask.py) | Jourmain |  |
| [`plot_vla_vram.py`](plot_vla_vram.py) | Jourmain |  |
| [`run_arena.sh`](run_arena.sh) | Jourmain |  |
| [`safetensors_header.py`](safetensors_header.py) | Jourmain |  |
| [`scan_to_isaac.py`](scan_to_isaac.py) | Jourmain |  |
| [`shape_fit.py`](shape_fit.py) | Jourmain |  |
| [`stl_bin_to_usd.py`](stl_bin_to_usd.py) | Jourmain |  |
| [`wrist_cam_mjpeg.py`](wrist_cam_mjpeg.py) | Jourmain |  |
| [`wrist_deproject.py`](wrist_deproject.py) | Jourmain |  |
| [`wrist_jaw_mask.png`](wrist_jaw_mask.png) | Jourmain |  |
