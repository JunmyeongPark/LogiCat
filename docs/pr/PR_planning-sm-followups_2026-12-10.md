# 상태기계 실물 시험 반영: 이벤트 행 ID, Wi-Fi 카메라 대역, 미션 순서 매개변수, #28·#29

`planning/sm-followups` → `main`. 커밋 17개, 42개 파일, +1065/−136. main 최신(#27·#30)과 충돌은 없습니다.

## 요약

- **상태기계 기록:** `/mission/events`의 모든 전이 이유가 전이표 행 ID로 시작합니다(`H1: /hw/start`, `S11: …`). 대시보드는 이 행 ID로 전이를 셉니다.
- **실물에서 찾은 문제를 고쳤습니다(12-10 미로).**
  - 손목 카메라 영상이 Wi-Fi를 넘쳐 `/detect`가 18–68 s 걸렸고 `/scan`도 늦었습니다(H05). 지금은 `/detect` 0.5–1.1 s입니다.
  - `/hw/reset` 직후 바로 다시 FAULT가 나던 문제를 고쳤습니다.
  - 이슈 #29(집기 실패 뒤 팔을 든 채 주행)를 고쳤습니다.
- **미션 순서·실물 미로용 매개변수를 추가했습니다.** 모두 기본값은 꺼짐(예전 동작)입니다.
  - 제자리 탐색으로 시작, 함 태그 3개 모두 읽기 + 못 가면 짐작(S18)
  - unknown 물체 처리
  - 함 앞 정밀 정지(이슈 #28)
  - 집기 없이 상태 전이만 보는 `dwell`
- **관제 화면용 토픽을 추가했습니다(팀원 요청).** `/mission/objects`, `/mission/bins`와 새 메시지 `RecycleBinArray`입니다.
- **함 보기 자세에서 태그 위치가 틀어지던 문제를 막았습니다.** 함 벽을 바닥으로 잘못 맞추면 태그가 로봇 뒤 0.24 m에 찍혔습니다. 이제 맞춘 바닥 평면을 TF와 대조합니다.

## 먼저 볼 것: 기본 동작이 바뀌는 것

| 바뀐 것 | 예전 | 지금 | 영향 |
|---|---|---|---|
| D435 프레임 수 (`robot.launch.py camera_fps`) | 30 fps | **6 fps** (6 / 15 / 30 고름) | 데이터 수집이나 원격조종에서 30 fps가 필요하면 `camera_fps:=30` |
| D435 컬러 JPEG 품질 (`config/d435.yaml`) | 95 | **60** | 더 높게 쓰려면 `ros2 param set /camera camera.color.image_raw.compressed.jpeg_quality 90` |
| 바닥 평면 검사 (`perception.plane_max_tilt_deg` 12°, `plane_max_height_error` 0.06 m) | 없음 | **켜짐** | 손목 카메라 FK가 예전처럼 41° 틀어진 로봇은 둘 다 `0`(끔) |
| `/mission/events` 이유 문자열 | 행 ID 없음 | `<행>: …`, 거절 H2·H7도 이벤트(`from == to`), 행 없는 동작은 `act/<종류>: …` | 이유 문자열을 파싱하는 도구가 있으면 확인 |
| 기록으로 정하는 다음 일의 행 (W3, K4, C9, R1, L3 …) | `S1`·`S2`로 찍힘 | 그 행 그대로 | 다음 상태와 task는 같음. 표시만 바뀜 |
| `HwState.warnings` | – | 아직 한 번도 못 받은 항목을 `not ready: <항목>`으로 | 고장이 아니라 경고 |

- Pi는 bringup 패키지(`d435.yaml`, `robot.launch.py`)를 받아 빌드해야 합니다.
- PC는 `logicat_interfaces`(새 메시지), `logicat_mission`, `logicat_perception`, `logicat_control`을 다시 빌드해야 합니다.

## 바뀐 것

| 영역 | 내용 |
|---|---|
| `logicat_mission` 상위 SM | 감시(`/scan`·`/joint_states`·`/odom`), `/battery_state`, `/estop` 구독을 따로 콜백 그룹에 둡니다. 예전에는 `/hw/reset`이 `switch_controller`를 기다리는 동안 구독이 멈춰, reset 직후 H05로 다시 FAULT가 났습니다. 가짜 하드웨어로 재현하고 고쳤습니다. 이유 문자열에 행 ID를 넣고, `not ready` 경고를 냅니다 |
| `logicat_mission` 하위 SM | `decide()`가 행 ID를 유지합니다(main #17 뒤 L3·L4가 다시 보임). `reverse_out`(main #19)을 `act/` 이벤트로 냅니다. 새 행 S18: 셋째 함 앞에 끝내 못 가면 태그 둘로 남은 종류를 짐작합니다. P9로 치운 물체를 놓으면 함 앞 보기 횟수를 다시 채웁니다 |
| `logicat_mission` planning_master | #29: PATH_PLANNING에 들어가면 팔이 주행(들고 있으면 운반) 자세에서 0.10 rad 넘게 벗어났을 때 그 자세부터 보냅니다. #28: `path_tracker.precise_bin_view`. 관제 토픽 `/mission/objects`·`/mission/bins`(reliable + transient_local, 내용이 바뀔 때만) |
| `logicat_mission` search·pick | `Detect.floor_plane`을 TF와 대조합니다. 어긋나면 그 장면의 바닥 물체는 버리고 태그는 TF로 지도에 놓습니다. pick 다시 보기도 TF를 씁니다 |
| `logicat_interfaces` | 새 메시지 `RecycleBinArray.msg`(함 번호 순서, `checked`). 짐작한 함은 `source TAG` + `tag_id -1`입니다 |
| `logicat_perception` | `image_reliability`(best_effort 기본 \| reliable), `image_subscription`(always 기본 \| on_demand, `image_linger` 5 s). 실물 예시 `real_detect.example.yaml`은 reliable + on_demand |
| `logicat_control` | `arm.pick_method: dwell`(기본은 ik 그대로). 팔을 뻗지 않고 그리퍼만 "쥠" 값으로 둡니다. 상태 전이 시험용이고, F21·F22 검사는 그대로입니다 |
| bringup | `d435.yaml`(JPEG 60) 새 파일, `d435_stereo.yaml`에도 같은 줄, `camera_fps` 인자 |
| 도구·문서 | 대시보드가 이벤트의 행 ID로 H 행·거절·동작을 셉니다(예전 빌드용 `/rosout` 패턴은 남김). 전이표 HTML이 코드의 92개 행을 모두 싣습니다. 설계·미션 흐름 문서를 main #17·#19에 맞췄습니다 |

### 새 매개변수 (기본값 = 예전 동작)

| 매개변수 | 기본 | 켜면 |
|---|---|---|
| `search.scan_at_start` | false | 처음 시작(W3)에서 제자리 탐색 한 번. 재개 때는 안 함 |
| `target_planner.infer_last_bin` | true | false: 태그 둘로 셋째를 짐작하지 않고 셋째 함 앞에도 감. 못 가면 S18 |
| `target_planner.unknown_objects_block` | true | false: 기록된 unknown 물체를 경로 장애물에서 뺌 |
| `search.unknown_wall_margin` | 0.0 | 벽·박스에서 이 거리 안의 unknown은 기록하지 않음(실물 미로 0.10) |
| `path_tracker.precise_bin_view` | false | 함 앞 태그 보기도 마지막 0.30 m를 접근 모드로, 2 cm / 0.05 rad에 정지(#28) |
| `arm.travel_tolerance` | 0.10 rad | #29 판정 기준 |
| `control_master arm.pick_method` | ik | `dwell`: 집기 없이 상태 전이만 확인 |

## 시험

- **단위 시험:** `logicat_mission` 215개 통과(실패·오류 0, `sim_mission_flow` 제외, 47a57ca 기준). `logicat_control` 64/64, `logicat_perception` 6/6.
- **가짜 세계:** `mission_flow_world.py` p3, p3_miss, 무작위 seed 2 통과. seed 1은 한 번 F40이 났고 다시 돌리면 통과했습니다. 실물 미로 설정 5판 DONE 3/3. 새 시나리오 `p3_miss_all`(집기 매번 실패)과 주행 중 팔 자세 감시를 추가했습니다.
  - p3_hidden은 예전부터 기대 행 E1이 없어 FAIL입니다(판정 기준 문제).
  - 새 순서에서는 셋째 함 앞에서 0.5 m 후진하다 못 본 카톤에 닿습니다. 이것은 남은 문제입니다.
- **실물(12-10 미로, windforce08 로봇, 미션 7판):**
  - 카메라 6 fps + JPEG 60 + reliable: ping 570 ms → 30 ms, `/detect` 0.5–1.1 s
  - estop → `/hw/reset` → `/hw/start` 재개 정상
  - 함 앞에서 태그 30·31·32 모두 읽음
  - #29 동작 확인
  - S18 첫 동작(셋째 함 → paper 짐작)
  - 결과 정리: <https://claude.ai/artifact/DHmwVCujfXdy4FR4WH4SFS>
- **실물에서 아직 안 본 것:**
  - 집기부터 귀가까지(C7 → K3 → L4 → K12 → K13). 함에 넣은 물체는 아직 0개입니다.
  - `dwell`, 바닥 평면 검사, `unknown_wall_margin`, 관제 토픽
  - `precise_bin_view`: 같은 고침을 팀원 로봇에서 하드코딩으로 확인한 결과는 있습니다(`fix/mission-bin-view-precise` 006350c)

## 남은 것

- **H06 기준값:** AMCL(`transform_tolerance` 1.0 s)이면 `map → odom` 스탬프가 1 s 앞섭니다. 그래서 `localization.max_future` 0.2로는 `/hw/start`가 항상 거절됩니다. 실물 미로 설정에서는 1.2로 두었습니다. 저장소 기본값을 어떻게 할지는 팀과 정해야 합니다.
- **H05 무응답:** "controller_manager not answering"이 두 번 났고 원인을 아직 못 찾았습니다.
- **#28 기본값:** `precise_bin_view`를 기본으로 켤지 정해 주세요. 지금은 꺼져 있습니다. 켜면 `fix/mission-bin-view-precise`는 따로 병합하지 않아도 됩니다.

관련: #28, #29

🤖 Generated with [Claude Code](https://claude.com/claude-code)
