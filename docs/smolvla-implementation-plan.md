# SmolVLA 분기 구현 계획서

작성일: 2026-12-01. [도입 지시서](smolvla-instructions.md)와 [분기 지시서](smolvla-branch-instructions.md)를 합쳐, 실제로 만들 코드와 순서를 정리한 계획입니다. 무엇을 왜 하는지는 두 지시서를 따르고, 이 문서는 **무엇을 어디에 만드는지**를 정합니다.

## 최종 결과물

재활용품 하나에 대해 아래 흐름이 노트북 한 대(8GB)에서 돕니다.

```
관측 자세 도착 → 언어 경로: 손목 이미지 → JSON {material, target_id}
             → 코드: JSON → 과제 문장 ("pick the can and place it in the can bin" 등)
             → 행동 경로: SmolVLA가 팔 5차원 chunk 출력 → 집기·놓기
놓은 뒤      → 언어 경로: 결과 보고 JSON
```

언어 경로는 두 구현을 같은 인터페이스로 갈아 끼울 수 있게 만듭니다.
- **분기 구조:** SmolVLA VLM 앞쪽 16층 **가중치** 공유 + 원본 SmolVLM2 층 16~31·norm·LM head. 행동 경로의 계산 결과를 그대로 쓰는 방식(D)은 예비 결과에서 실패해, 언어는 원본 입력 형식으로 앞쪽을 다시 계산합니다(A3, [분석](smolvla-branch-analysis.md))
- **별도 모델:** SmolVLM2-500M 원본 그대로 (대체 경로, 기준선)

## 이미 확인한 것

- `smolvla_base`는 `SmolVLM2-500M-Video-Instruct`의 텍스트 층 0~15만 담고 있습니다(원본 32층). 공유 키 345개의 shape이 원본과 같습니다. 자세한 내용은 분기 지시서 1단계 결과에 있습니다.
- 가중치 **값**이 같은지는 아직 확인하지 않았습니다([확인 계획서](smolvla-weight-check-plan.md) B). 이것이 분기 구조 전체의 전제라 가장 먼저 합니다.

## 만들 파일

| 파일 | 역할 | 관련 단계 |
|---|---|---|
| `tools/safetensors_header.py` | 체크포인트 키 조회 (완료) | 분기 1 |
| `tools/compare_vlm_weights.py` | 공유 가중치 값 비교 | 분기 1 |
| `learning/smolvla/requirements.txt` | LeRobot 전용 venv 의존성 (Isaac venv와 분리) | 도입 1 |
| `learning/smolvla/bench_memory.py` | 추론·학습 VRAM과 시간 측정 | 도입 1 |
| `learning/smolvla/to_lerobot.py` | teacher 에피소드 → LeRobot 데이터셋 (팔 5차원) | 도입 2 |
| `learning/smolvla/train.sh` | 파인튜닝 실행 (VLM 동결 설정을 명시적으로 고정) | 도입 3 |
| `learning/smolvla_branch.py` | 분기 모듈: hook, KV cache·position ids 연결, 생성 루프, 켜고 끄기 | 분기 2 |
| `learning/smolvla/language.py` | 언어 경로 인터페이스와 두 구현 (분기 / 별도 모델), JSON 파싱, 과제 문장 변환 | 분기 2·5 |
| `tests/test_branch_equivalence.py` | 원본 입력에서 분기 logits = 원본 logits | 분기 3 |
| `learning/smolvla/eval_material.py` | 재질 정확도 측정 (구성 A~D, 기준선 비교, 선형 분류기) | 분기 4·5 |
| Isaac 평가기의 SmolVLA 컨트롤러 | 기존 평가기에 추가, 분기 on/off | 도입 4, 분기 6 |

파일 이름과 위치는 구현하면서 바뀔 수 있고, 바뀌면 이 표를 고칩니다.

## 언어 경로 인터페이스

```python
class MaterialReader(Protocol):
    def read(self, image, prompt: str) -> dict: ...   # {"material": ..., "target_id": ...} 또는 파싱 실패 표시
```

- 분기 구현과 별도 모델 구현이 같은 인터페이스를 씁니다. 미션 코드는 어느 쪽인지 모릅니다.
- JSON 파싱 실패는 예외 대신 실패 값으로 돌려주고, 평가에서는 오답으로 셉니다.

## 순서와 갈림길

0. **손목 카메라 이전** — URDF는 완료(`c81fbcf`). 남은 일은 Isaac 장면에서 손목 시점 확인, 새 관절 한계에 맞춘 teacher 데이터 재생성입니다. 1과 병행할 수 있습니다.
1. **가중치 값 비교** (분기 1-B) — 다르면 분기 구조를 중단하고, 언어 경로는 별도 모델로만 만듭니다. 나머지 계획은 그대로입니다.
2. **환경과 메모리 측정** (도입 1) — 학습이 8GB에 안 들어가면 gradient checkpointing·batch 축소 후 재측정합니다.
3. **데이터 변환** (도입 2)
4. **파인튜닝** (도입 3) — VLM 동결, 행동 출력단과 상태 projection만 학습
5. **분기 모듈과 연결 검증** (분기 2~3) — 3~4와 병행할 수 있습니다(파인튜닝 결과가 필요 없음).
6. **입력 형식 분석과 기준선 비교** (분기 4~5) — 미션 경로에 분기와 별도 모델 중 무엇을 쓸지 결정합니다.
7. **Isaac 평가** (도입 4, 분기 6) — SmolVLA 단독, 분기 부착, ACT를 같은 조건으로 비교합니다.
8. **미션 연결** — 언어 경로 → 과제 문장 → 행동 경로를 한 에피소드로 묶어 Isaac에서 재활용품 분류를 끝까지 돌립니다.
9. **원격 추론** (도입 5) — 실물 단계

## 결정된 것

- **카메라 (2026-12-01):** URDF의 전면 D435를 손목으로 옮깁니다. 카메라는 손목 1대만 씁니다.
  - 지금은 `turtlebot3_manipulation.urdf.xacro`에서 `sensor_d435`가 `base_link`에 `camera_mount_xyz/rpy` 인자로 붙어 있습니다. 이를 팔 끝 링크 기준으로 옮깁니다.
  - (2026-12-02) waffle-mpx-lyrical `f6c5ee1`의 손목 마운트를 가져와 기본 URDF로 바꿨습니다. 실제 브라켓 메시와 장착 위치가 들어 있습니다: `link5` → `wrist_bracket` → D435 (`xyz 0.0325 0 0.0581`, pitch 30°). 장착 위치는 임시값이 아니므로, 랜덤화는 조립 오차 정도의 작은 범위만 두면 됩니다.
  - 같은 변경으로 차체 Pi 카메라(`pi_camera_optical_frame`, Isaac 토픽 `/pi_camera/image_raw`)가 추가되고, joint3·joint4 상한이 바닥 집기용으로 줄었습니다(joint3 ≤ 0.25, joint4 −1.30~0.35 rad). teacher 궤적이 이 한계 안에 있어야 합니다.
  - 기존 teacher 데이터(seed 601–606)는 전면 카메라 이미지라 SmolVLA 학습에 쓸 수 없습니다. 손목 카메라로 다시 생성합니다.
  - D435를 손목에 달면 팔 끝 질량이 늘어납니다(D435 약 72g, 브라켓 별도). 실물 단계에서 그리퍼 가반하중과 관절 토크 여유를 확인해야 합니다.
  - (2026-12-02) 실물 손목 장착 후 DYNAMIXEL Wizard에서 손으로 움직여 잰 관절 범위입니다(Present Position, 180° = 2048 = 0 rad). 모터의 Min/Max Position Limit 레지스터는 공장값(0~4095)이라 실제 범위를 막지 않습니다. rad 변환은 `(deg − 180)·π/180`이며, URDF 관절 부호와 같은 방향인지는 아직 확인하지 않았습니다.

    | ID | 관절 | 실측 (deg) | rad | URDF `floor_pick` (rad) |
    |---|---|---|---|---|
    | 11 | joint1 | 180 ~ 360 | 0 ~ 3.14 | −2.83 ~ 2.83 |
    | 12 | joint2 | 62 ~ 285 | −2.06 ~ 1.83 | −1.79 ~ 1.12 |
    | 13 | joint3 | 62 ~ 285 | −2.06 ~ 1.83 | −0.94 ~ 0.25 |
    | 14 | joint4 | 42 ~ 260 | −2.41 ~ 1.40 | −1.79 ~ 0.35 |
    | 15 | 그리퍼 | 열림 90, 닫힘 −50.4 | — | — |

    - 모터 구성: 바퀴 ID 1·2 XM430-W210, 팔 ID 11~15 XM430-W350, 모두 1 Mbps, 프로토콜 2.0.
    - 손목 쪽 커스텀 케이블의 핀 순서가 뒤집혀 DATA선이 묶이면서 바퀴까지 무응답이 됐었습니다. 평평하게 폈을 때 양 끝 커넥터의 걸쇠가 반대 면을 봐야 1-1 결선입니다.
    - 관측 자세(nominal pose)는 손목 카메라 영상을 보면서 정합니다.

## 결정이 필요한 것

- **손목 카메라 랜덤화 범위:** 장착 위치는 URDF에 있으므로, 조립 오차 범위만 정하면 됩니다.
- **재활용품 데이터:** 현재 teacher 데이터는 색 큐브(red/blue)입니다. 재질 분류 평가와 미션 연결에는 플라스틱·종이·캔 물체가 든 Isaac 장면과 teacher 데이터가 따로 필요합니다.
- **분기 판단 기준:** 분기 5단계의 "크게 낮으면"의 허용 차이를 실험 전에 정합니다.
- **action 차원:** `smolvla_base`는 6차원 상태·행동으로 사전학습됐고, 우리는 5차원입니다. LeRobot이 `max_action_dim`(32)으로 패딩하므로 그대로 될 것으로 보지만(추정), 데이터 변환 때 확인합니다.

## 규칙

- 단계마다 따로 커밋합니다.
- 장면 차이는 실측하지 않고 도메인 랜덤화로 다룹니다.
- 클라우드 GPU는 쓰지 않습니다.
- 수치는 실측만 표에 넣고, 추정은 "추정"으로 표시합니다.
