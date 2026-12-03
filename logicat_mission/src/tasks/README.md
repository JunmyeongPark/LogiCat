# tasks/ — Search, Pick, Place

헤더는 `include/logicat_mission/tasks/`, 구현은 이 폴더에 있습니다. 세 모듈 모두 [planning/README.md](../planning/README.md)의 "모듈 공통 형태"를 따릅니다: `start(request_id, …)`, `cancel()`, 결과는 `EventSink`로.

| 파일 | 상태 기계 상태 | 결과 이벤트 | 설계 |
|---|---|---|---|
| `search.{hpp,cpp}` | SEARCH | `SearchResult` | 4.4 |
| `pick.{hpp,cpp}` | PICK | `PickResult` | 4.5 |
| `place.{hpp,cpp}` | PLACE | `PlaceResult` | 4.6 |

세 모듈 모두 지금은 뼈대(TODO)입니다.

## search

차체는 멈춘 채 팔만 돌려 주변 바닥을 훑습니다.

1. 팔을 관측 자세로 옮깁니다(그리퍼 닫음. 열면 jaw가 화면 가운데를 가림).
2. joint1을 −60°, −30°, 0°, +30°, +60° 순으로 돌립니다. 단계마다 0.5 s 기다린 뒤 PC 인식에 `Detect` action을 요청합니다.
3. 검출 결과(카메라 좌표)를 `map` 좌표로 바꿔 target_planner에 넘깁니다.
4. 끝나면 팔을 주행 자세로 되돌립니다.

결과의 fault: `""`(정상), F10(아무것도 없음), F11(종류 불확실만 있음), F12(카메라 자세를 못 구함).

**카메라 자세 주의:** 손목 카메라의 기울기가 URDF 계산(15.2°)과 실제(뎁스 바닥 56.7°)에서 41° 어긋납니다. 원인은 joint4 영점이나 브래킷 각도로 좁혀졌지만 아직 해결되지 않았습니다. 그래서 카메라 높이·pitch·roll은 `Detect` 결과의 바닥 평면(`floor_plane`)에서 얻고, FK에서는 방향(yaw)과 위치만 씁니다.

## pick

1. 차체가 멈출 때까지 기다립니다(0.005 m/s, 0.01 rad/s 미만이 0.5 s).
2. 다시 관측합니다.
3. **집기 가능 검사:** 물체가 바퀴축 앞 0.13–0.20 m·좌우 ±0.05 m 안인지, 그리퍼가 비었는지, 종류가 정해졌는지, 뎁스가 유효한지 봅니다. 하나라도 아니면 `PickResult(stage = Check, reason = …)`로 끝냅니다. reason은 NotInReach / NotFound / ClassUnknown / CannotGrasp입니다.
4. 통과하면 `ExecutePick` action을 부릅니다. 실행기는 SmolVLA 정책이나 IK 스크립트로 바꿔 끼울 수 있습니다. 입력은 종류, 세움·누움, 위치·yaw, 잡을 높이, 그리퍼 Goal Current, 과제 문장입니다.
5. **확인:** 그리퍼를 닫은 뒤 위치가 완전히 닫힌 값(−0.010 m)보다 0.002 m 이상 크면 잡은 것으로 봅니다. 결과는 `PickResult(stage = Execute, success, fault)`, fault는 F21(빈손)이나 H01/H02(모터)입니다.

## place

1. **놓기 가능 검사:** 재활용함 앞에 정밀 접근이 끝났는지, 들고 있는지, 재활용함 종류가 물체 종류와 맞는지 봅니다(can → can, bottle → plastic, carton → paper). 실패하면 `PlaceResult(stage = Check, reason = BinNotSeen / ClassMismatch)`입니다.
2. 통과하면 `ExecutePlace` action을 부릅니다(pick과 같은 방식으로 교체 가능).
3. **확인:** 그리퍼가 비었는지 봅니다. 결과는 `PlaceResult(stage = Execute, success, fault)`, fault는 F31(밖으로 떨어짐)이나 F22(놓기 전에 빠짐)입니다.

## 시간 제한

모듈 안에서 시간 제한을 따로 재지 않습니다. 상태마다 planning_master가 잽니다(구현 예정). 제한은 `search.timeout` 60 s, `pick.timeout`·`place.timeout` 30 s(설계 9.4절)이고, 넘으면 `cancel()`을 부른 뒤 `Timeout` 이벤트를 냅니다.
