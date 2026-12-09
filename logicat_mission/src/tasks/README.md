# tasks/ — Search, Pick, Place

헤더는 `include/logicat_mission/tasks/`, 구현은 이 폴더에 있습니다. 세 모듈 모두 [planning/README.md](../planning/README.md)의 "모듈 공통 형태"를 따릅니다: `start(request_id, …)`, `cancel()`, 결과는 `EventSink`로.

| 파일 | 역할 | 결과 이벤트 | 설계 |
|---|---|---|---|
| `search.{hpp,cpp}` | SEARCH: 팔 회전 스캔, 검출을 `map`에 등록 | `SearchResult` | 4.4 |
| `pick.{hpp,cpp}` | PICK: 집기 가능 검사(판단) → `ArmGoal` PICK(control이 실행) → 확인 | `PickResult` | 4.5 |
| `place.{hpp,cpp}` | PLACE: 놓기 가능 검사(판단) → `ArmGoal` PLACE(control이 실행) | `PlaceResult` | 4.6 |
| `arm_motion.{hpp,cpp}` | control 창구(팔): `ArmGoal`(POSE, PICK, PLACE, STOP) 보내고 `ArmStatus`를 콜백으로. 팔을 실제로 움직이는 건 control | 콜백 | 4.4 |
| `floor_geometry.{hpp,cpp}` | 카메라 검출 → `map` 좌표(바닥 평면 사용) | – | 4.4 |

구현 완료(2026-12-03). mock 미션 전체 시험에서 확인했습니다(`test/mission_mock_world.py`).

## search

차체는 멈춘 채 팔만 돌려 주변 바닥을 훑습니다.

1. 팔을 관측 자세(`arm.observe_pose`)로 옮기고, joint1을 `search.joint1_angles_deg`(−60, −30, 0, 30, 60°) 순으로 돌립니다. K1(가까이 가서 다시 보기)은 `search.narrow_angles_deg`(−15, 0, 15°)만 씁니다.
2. 단계마다 `search.settle`(0.5 s) 기다린 뒤 PC 인식에 `Detect`(`perception.detect_action`, 기본 `/detect`)를 요청합니다.
3. 검출을 `map` 좌표로 바꿔 target_planner에 등록합니다. 물체는 같은 종류가 5 cm 안이면 같은 물체로 합칩니다. `bin_*` 검출은 재활용함으로 등록합니다(`detect_bins`일 때만).
4. 끝나면 팔을 주행 자세로 되돌리고 결과를 냅니다.

결과의 fault:
- `""`: 등록함. S1·S2·S5·S6 판단은 상태 기계가 합니다.
- F10: 아무것도 못 봄
- F11: 쓸 목표가 없고 종류가 정해지지 않은 물체만 있음. `object_id`는 가장 가까운 것입니다.
- F12: 모든 단계에서 바닥 평면이 없음. 일부 단계만 없으면 그 단계만 건너뜁니다.
- H 코드: `Detect`가 낸 것을 그대로 전합니다(S10).

**카메라 자세(41° 불일치 우회):** `floor_geometry`가 검출 위치를 `Detect` 결과의 바닥 평면에 내려 높이·pitch·roll을 정합니다. TF에서는 카메라의 x, y와 앞 방향(yaw)만 씁니다. 카메라 자기 x축에 대한 pitch 오차는 앞 방향을 바꾸지 않습니다. 단위 시험 `test_floor_geometry`가 TF pitch를 41° 틀리게 넣어도 위치가 1 mm 안으로 맞는 것을 확인합니다.
- `Detection.yaw`는 카메라 앞 방향(바닥에 투영)에서 반시계로 잰 각도로 해석합니다.

## pick

1. 차체가 멈출 때까지 기다립니다. `/odom`이 `pick.still_linear`·`still_angular`(0.005 m/s, 0.01 rad/s) 미만으로 `still_time`(0.5 s) 이어져야 합니다. `still_timeout`을 0보다 크게 두면 그 시간을 넘길 때 Error입니다(기본 0 = 끝까지 기다림).
2. 팔을 관측 자세(joint1 = `pick.observe_joint1_deg`)로 옮기고 `Detect`를 한 번 합니다. 기대 위치에서 `match_radius`(0.10 m) 안의 같은 물체를 찾습니다.
3. **집기 가능 검사**를 합니다. 통과하지 못하면 `PickResult(stage = Check)`로 끝납니다.
   - 없음 → NotFound
   - 종류가 다르거나 unknown → ClassUnknown
   - 일부만 보임, 또는 바퀴축 앞 0.13–0.20 m·좌우 ±0.05 m 밖 → NotInReach. 새 관측 위치로 물체를 옮겨 두므로 C1 재접근이 그 위치를 씁니다.
   - 그리퍼에 이미 무언가 있음 → Error
4. `ArmGoal` PICK을 control에 보냅니다(IK 방식, 나중에 VLA). 넘기는 값은 다음과 같습니다.
   - 위치(`base_link`), 종류, 자세, yaw
   - 물체 높이와 `grasp_height_ratio` 0.7
5. **확인:** 실행기가 성공이라고 해도 그리퍼가 비었으면(닫힌 값 + 0.002 m 이하) F21로 바꿉니다. 잡았으면 팔을 운반 자세로 옮긴 뒤 성공을 냅니다.

## place

1. 그리퍼가 비었으면 F22(놓기 전에 빠짐, L6)입니다.
2. 재활용함이 그 종류를 받지 않으면 `Check, ClassMismatch`입니다(can → can, bottle → plastic, carton → paper). 상태 기계가 검출한 재활용함이면 L1, 설정 좌표면 L2로 처리합니다.
3. `ArmGoal` PLACE에 재활용함 위치(`base_link`)와 함 종류를 넣어 control에 보냅니다. 성공하면 `ArmGoal` POSE drive로 팔을 주행 자세로 옮긴 뒤 성공을 냅니다.

재활용함을 다시 관측하는 검사(BinNotSeen)는 아직 하지 않습니다. 물체를 든 채로는 카메라가 가려질 수 있습니다(설계 9.6).

## 팔 자세

| 자세 | 값(joint1–4, rad) | 쓰는 곳 |
|---|---|---|
| 주행 `arm.drive_pose` | 0, −0.446, −1.072, 1.985 (2026-12-04부터 관측 자세와 같음. 전에는 0, −1.0, 0.7, 0.3) | search 끝, place 뒤, 복구(빈손), DONE |
| 관측 `arm.observe_pose` | 0, −0.446, −1.072, 1.985 (팀 관측 자세. 1.252는 joint4 혼 42° 보정 전 모터 각도) | search, pick 다시 관측 |
| 운반 `arm.carry_pose` | 0, −1.0, 0.7, 0.3 (예전 주행 자세 유지, 설계 9.6 미정) | pick 뒤, 복구(들고 있음) |

이동 시간은 가장 많이 움직이는 관절 기준 `arm.speed`(0.6 rad/s), 최소 `arm.min_duration`(1 s)입니다.

## 시간 제한

모듈 안에서는 전체 시간을 재지 않습니다. planning_master가 상태마다 잽니다(`timeouts.*`: search 60 s, pick 45 s, place 40 s). 넘으면 모든 요청을 취소하고 `Timeout` 이벤트를 냅니다.
