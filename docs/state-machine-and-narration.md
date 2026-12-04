# 상태 기계 구조, 상태 줄 규격, VLM 상태 문장 (초안)

작성일: 2026-12-03. 상태 목록과 코드 번호는 **초안**입니다. 팀에서 확정하면 이 문서를 고칩니다.

## 1. 목표 구조 (화이트보드)

```
상위 state machine  (Hardware)
├─ IDLE
├─ RUN  ──────────────►  하위 state machine으로 진입
└─ FAULT

하위 state machine  (Mission)
├─ Path planning
├─ Path tracking
├─ Pick
├─ Place
├─ Search
└─ FAULT
      │  state 전달 ──►  Planning Master.cpp
      ◄── 동작 완료 보고 / FAULT ──

Planning Master.cpp
├─ path_planner.cpp   전진경로 / 후진경로
├─ path_tracker.cpp   controller에 state 전달
├─ pick.cpp           잡기 가능 검사 → 잡기
├─ place.cpp          놓기 가능 검사 → 놓기
└─ search.cpp         arm 회전 × N
```

- **상위(Hardware):** IDLE·RUN·FAULT. RUN일 때 하위 미션 상태 기계가 돈다.
- **하위(Mission):** 경로 계획 → 경로 추종 → Search → Pick → Place, 자체 FAULT.
- **Planning Master:** 하위 상태 기계에서 state를 받아 해당 모듈을 실행하고, 동작 완료나 FAULT를 보고한다.

지금까지 만든 것의 위치:

| 모듈 | 들어가는 것 |
|---|---|
| search.cpp | 팔 N회 회전마다 바닥 물체 검출(depth 바닥 평면 + 원통·상자 피팅)과 VLM 패치 분류 |
| pick.cpp — 잡기 가능 검사 | 모양 피팅 결과(크기, 세움/누움, 팔 도달 거리 0.22–0.29 m) |
| pick.cpp — 잡기 | SmolVLA (Isaac 시연으로 파인튜닝) |
| 상태 문장 | 하위 상태 + Planning Master 보고 → 상태 줄 → 짧은 영어 구절 |

## 2. 상태 줄 형식 (초안)

```
State: PICK | object: can | target: 0.24 m, left 12 deg | attempt: 1
State: PLACE | object: bottle | bin: plastic
State: SEARCH | step: 3/8 | found: can, carton
State: FAULT | code: F21 | in: PICK | object: can
```

- 항상 `State`가 먼저 오고, 나머지는 `키: 값`을 `|`로 잇는다.
- `object`는 분류기 클래스: `can` / `bottle` / `carton` / `unknown`.
- 키 목록을 고정하면 템플릿 문장과 학습 데이터를 자동으로 만들 수 있다.

## 3. FAULT 코드 표 (초안)

| 코드 | 계층 | 발생 위치 | 의미 | 출력 예 |
|---|---|---|---|---|
| H01 | Hardware | 드라이버 | 모터 응답 없음 (ID 포함) | stopped, motor 14 not responding |
| H02 | Hardware | 드라이버 | 모터 과부하·과열 | stopped, motor overload |
| H03 | Hardware | 카메라 | 프레임 끊김 | stopped, camera is not sending frames |
| H04 | Hardware | 전원 | 배터리 전압 낮음 | stopped, battery low |
| F10 | Mission | search | N회 돌려도 물체 없음 | no object found after a full scan |
| F11 | Mission | search | 분류 불확실 (unknown·partial만 있음) | object seen but class unclear |
| F20 | Mission | pick | 잡기 불가 (닿지 않음·누움·크기 밖) | can is lying, cannot grasp |
| F21 | Mission | pick | 잡기 실패 (들었는데 비어 있음) | missed the can |
| F22 | Mission | pick | 운반 중 떨어뜨림 | dropped the can |
| F30 | Mission | place | 놓기 불가 (수거함 없음·가득 참) | bin not found |
| F31 | Mission | place | 놓기 실패 (밖으로 떨어짐) | missed the bin |
| F40 | Mission | path_planner | 경로 없음 | no path to target |
| F41 | Mission | path_tracker | 추종 실패·막힘 | blocked on the way |

- **H코드:** 상위(Hardware) FAULT로 보낸다.
- **F코드:** Planning Master가 보고하고, 하위 상태 기계가 재시도할지 상위로 올릴지 정한다(예: F21은 3회까지 재시도).
- 출력 예는 상태 문장의 정답(템플릿·학습 데이터)으로 쓴다.

## 4. VLM 상태 문장 실험 (2026-12-03)

목표 출력은 `holding a bottle, putting it into the plastic bin` 같은 짧은 영어 구절이다. 상태 기계가 사실(상태·클래스·거리·시도 횟수)을 갖고, VLM은 말로만 바꾼다. 가중치 공유 언어 경로(A3, SmolVLM2-500M)로 `learning/smolvla/state_narrate.py`를 돌렸다. 손목 실물 프레임 1장, 가짜 상태 7개, RTX 5060 Laptop 기준이다. 상태에 없는 숫자나 클래스가 나오면 버리고 템플릿으로 대체한다.

### 4.1 문장형 프롬프트, 영상 없이 (가장 나음)

| 상태 | 출력 | 판정 |
|---|---|---|
| SEARCH, 없음, 8 s | Searching the floor; nothing found yet after 8 seconds. | 정확 |
| SEARCH, can·bottle | …searching for a can and a bottle… for 12 seconds. | 12초 지어냄 → 거부 |
| APPROACH can 0.35 m 왼쪽 20° | …approaching the can, 0.35 meters away and 20 degrees to the left. | 정확 |
| PICK carton | …picking up a carton of milk. | 대체로 맞음 |
| PICK 재시도 | …picking up the can. | 재시도 정보 빠짐 |
| PLACE bottle → plastic | …searching the floor for a bottle and a plastic bin. | 틀림 |
| ERROR motor 14 | …"ERROR" with no response from the motor ID 14. | 맞음 |

지연: 문장당 0.3–0.8 s.

### 4.2 문장형 프롬프트, 영상 포함

상태를 무시하는 경우("The floor is clean.")와 예시 숫자를 베끼는 경우(0.42 m, 15°)가 나왔고, 32토큰 제한에 걸려 두 번 끊겼다. 지금은 영상 입력이 오히려 해롭다.

### 4.3 짧은 구절 프롬프트 (상태별 예시 7개 추가)

7개 상태 모두 "The robot is searching for …"로 무너졌고, 3개 상태에서 "carton of milk"를 지어냈다. 500M 모델은 프롬프트가 길어지면 지시를 놓친다. 이 변경은 커밋하지 않았다.

**결론:** 프롬프트만으로는 원하는 구절 형식이 안정적으로 나오지 않는다. 상태가 확정되기 전에는 프롬프트를 더 손보지 않는다.

## 5. 앞으로의 방법 (상태 확정 후)

- **템플릿:** 상태 줄의 키로 구절 틀에 값을 끼운다. 원하는 형식과 똑같이 나오고 틀리지 않는다. 확정 전까지는 이걸 쓴다.
- **뒤쪽 층만 학습:**
  - SmolVLA는 SmolVLM2의 앞쪽 16층만 쓰고, A3의 언어 경로는 그 위에 뒤쪽 층과 LM head를 이어 붙인다. 앞쪽을 얼리고 뒤쪽(LoRA)만 학습하면 **VLA 행동 출력은 그대로**다.
  - 데이터는 상태 줄 → 구절 쌍으로, 2·3절 규격에서 템플릿으로 수백 개를 만든다. 노트북 GPU로 몇 분이면 된다.
  - 바닥 물체 분류도 뒤쪽 층을 지나므로 영향을 받을 수 있다. 대책은 둘 중 하나다.
    - 분류할 때 LoRA를 끈다.
    - 학습 데이터에 분류 질문·답(실물 패치, Isaac 패치, 원래 모델이 확신한 패치)을 섞는다(예: 상태 문장 70%, 분류 30%).
  - 학습 후에는 실물 패치로 분류 정확도가 그대로인지 확인한다.
