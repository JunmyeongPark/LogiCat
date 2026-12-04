# logicat_interfaces

LogiCat 상태 기계와 미션 모듈이 주고받는 메시지와 action입니다. C++과 Python에서 같은 정의를 씁니다. 설계는 [docs/state-machine-design.md](../docs/state-machine-design.md) 5·7절에 있습니다.

## 메시지

| 메시지 | 내용 | 쓰는 곳 |
|---|---|---|
| `FaultCode` | 고장 코드 하나(code, detail)와 코드 상수 | 모든 상태·결과 |
| `HwState` | 하드웨어 상태(IDLE/RUN/FAULT), 고장 목록, 경고, 배터리 전압 | `/hw/state` |
| `MissionState` | 미션 상태, 현재 작업(종류·대상·시도), 주행 모드, 개수, 마지막 고장, 상태 줄 | `/mission/state` |
| `MissionEvent` | 상태 전이 하나(어느 상태 기계, 이전→다음, 이유, 고장, 상태 줄) | `/mission/events` |
| `FloorObject`, `FloorObjectArray` | 바닥 물체(종류, 세움·누움, `map` 위치·yaw, 높이, 신뢰도, 상태) | target_planner |
| `RecycleBin` | 재활용함(종류, `map` 위치·방향, 출처: 설정/검출) | target_planner |
| `Detection` | 카메라 한 장면에서 찾은 물체 하나(카메라 좌표) | `Detect` 결과 |

상수로 정한 값:
- 물체 종류: `can`, `bottle`, `carton`, `unknown` (분류기·VLA 계획과 같은 이름)
- 재활용함: `can`, `plastic`(bottle), `paper`(carton)
- 상태 번호: `MissionState.WAIT` = 0 … `DONE` = 7, 작업 종류 `TASK_*`, 주행 모드 `MODE_*`

## FAULT 코드

| 코드 | 뜻 | 처리 |
|---|---|---|
| H01 | 모터 무응답 | 상위 FAULT |
| H02 | 모터 과부하·과열 | 상위 FAULT |
| H03 | 손목 카메라 프레임 끊김 | 상위 FAULT |
| H04 | 배터리 낮음 | 상위 FAULT |
| H05 | `/scan`·`/odom`·`/joint_states` 끊김, 컨트롤러 비활성 | 상위 FAULT |
| H06 | `map → odom` 오래됨, PC–Pi 시계 차이 | 상위 FAULT |
| H07 | 비상 정지 | 상위 FAULT |
| F10, F11, F12 | 스캔에 물체 없음, 종류 불확실, 카메라 자세 실패 | 미션이 재시도 또는 상위로 |
| F20, F21, F22 | 잡기 불가, 빈손, 운반 중 떨어뜨림 | 〃 |
| F30, F31 | 놓기 불가, 밖으로 떨어짐 | 〃 |
| F40, F41 | 경로 없음, 추종 실패·막힘 | 〃 |
| F90 | 모듈 오류(결과 없음·거부·형식 오류, 집기·놓기 시간 초과) | 재시도 없이 미션 FAULT |

H 코드는 상위(하드웨어) 상태 기계로 가고, F 코드는 미션 상태 기계가 재시도할지 상위로 올릴지 정합니다. 처리 규칙은 설계 7절과 9.2.3절에 있습니다.

## Action

| action | 서버 | 목표 → 결과 |
|---|---|---|
| `Search` | planning_master의 search 모듈 | 스캔 각도, 재활용함도 찾을지 → 물체·재활용함 목록, fault |
| `Detect` | PC 인식 | 프레임 수 → 카메라 좌표 검출 목록, **바닥 평면**(카메라 자세용), fault |
| `ExecutePick` | PC 집기 실행기(SmolVLA 또는 IK) | 종류, 세움·누움, 위치(`base_link`)·yaw, 잡을 높이, 그리퍼 Goal Current, 과제 문장 → 성공, fault, 닫은 뒤 그리퍼 위치·전류 |
| `ExecutePlace` | PC 놓기 실행기 | 종류, 재활용함 종류, 놓을 위치, 과제 문장 → 성공, fault |

`ExecutePick`·`ExecutePlace`의 필드는 VLA 담당과 맞출 인터페이스(VLA 계획 D9) 제안입니다. 합의 결과에 따라 바뀔 수 있습니다.

```bash
ros2 interface show logicat_interfaces/action/ExecutePick
```
