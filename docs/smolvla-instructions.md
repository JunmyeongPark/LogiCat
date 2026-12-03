# SmolVLA 도입 지시서

작성일: 2026-11-30. [VLA 방식 비교](vla-architecture-comparison.md)의 "4. VLA 학습" 단계를 실행하기 위한 작업 지시입니다.

## 결정 사항

- **모델:** LeRobot SmolVLA (`lerobot/smolvla_base`, 4.5억 파라미터)
- **배치:** Raspberry Pi 4는 센서와 관절 제어만 맡고, 학습과 추론은 RTX 5060 Laptop(8GB)에서 합니다.
- **비용:** 클라우드 GPU를 쓰지 않습니다.

### 선택 근거 (원문 확인 완료)

| 항목 | SmolVLA | GR00T N1.7-3B (탈락) |
|---|---|---|
| 라이선스 | 코드와 가중치 모두 Apache-2.0. 백본 SmolVLM2-500M도 Apache-2.0 | 코드 Apache-2.0, 가중치 NVIDIA Open Model License |
| 공식 하드웨어 사양 | "단일 소비자용 GPU에서 학습 가능" (VRAM 수치는 명시 안 됨) | 추론 16GB 이상, 파인튜닝 40GB 이상 GPU 권장 |
| 8GB 노트북 | 학습과 추론 모두 가능할 것으로 예상 (1단계에서 확인) | 4비트 양자화하면 추론은 가능성 있음. 학습은 불가 |

SmolVLA 논문 성공률(%)입니다. π0은 33억~35억 파라미터입니다.

| 벤치마크 | SmolVLA | π0 | 기타 |
|---|---|---|---|
| LIBERO 평균 | 87.3 | 86.0 | OpenVLA 76.5 |
| Meta-World 평균 | 57.3 | 47.9~50.5 | — |
| SO-100 실물 | 78.3 | 61.7 | ACT 48.3 |

GR00T은 SmolVLA 논문의 비교 대상에 없어서, 둘을 직접 비교한 수치는 없습니다.

출처: [SmolVLA 논문](https://arxiv.org/abs/2506.01844) · [SmolVLA 블로그](https://huggingface.co/blog/smolvla) · [smolvla_base](https://huggingface.co/lerobot/smolvla_base) · [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T)

## 작업 단계

### 1. 환경과 메모리 확인

- 별도 venv에 LeRobot과 SmolVLA 의존성을 설치합니다. Isaac Lab venv와 섞지 않습니다.
- RTX 5060(Blackwell)에서 PyTorch CUDA가 동작하는지 확인합니다.
- `smolvla_base`로 아래를 측정합니다.
  - 추론: 1회당 시간과 VRAM
  - 학습: bf16, batch 1~8에서 몇 스텝 돌려 최대 VRAM 측정. 메모리가 터지면 gradient checkpointing을 켜고 batch를 줄입니다.
- **완료 기준:** 학습 한 스텝 이상, 추론 반복 실행이 성공하고 수치를 기록함.

#### 1단계 결과 (2026-12-01)

환경: `~/.venvs/smolvla` (Python 3.12, LeRobot `aa2cdaef`, torch 2.15.0+cu132, transformers 5.22.2), RTX 5060 Laptop 8GB, Blackwell(sm_120) CUDA 정상 동작. 측정: `learning/smolvla/bench_memory.py` → `learning/smolvla/bench-memory.json`.

- 설정: 팔 5차원 상태·행동, 카메라 입력 480×640, chunk 50, flow matching 10스텝. 입력은 무작위 값입니다(실제 데이터 아님).
- 파라미터: 전체 4.50억, 학습 대상 1.00억(행동 출력단 + 상태 projection, VLM 동결).
- 가중치만 올렸을 때 VRAM: 1.13GB.
- VRAM은 PyTorch 할당량 기준이고, nvidia-smi에는 이보다 조금 더 크게 나옵니다.

| 카메라 | 추론 지연 (chunk 1회, 중앙값) | 추론 최대 VRAM | 학습 최대 VRAM: batch 1 / 2 / 4 / 8 / 16 |
|---|---|---|---|
| 1대 (손목) | 135ms | 1.20GB | 1.92 / 1.93 / 2.04 / 2.54 / 3.49GB |
| 3대 | 233ms | 1.20GB | 1.94 / 2.11 / 2.65 / 3.74 / 5.90GB |

- 학습은 bf16 autocast, AdamW, gradient checkpointing 없이 batch 16까지 OOM 없이 돌았습니다.
- chunk 1회(50스텝 행동)를 135ms에 만들므로, chunk 전체를 실행하는 동안 다음 추론이 끝나기에 충분합니다.

### 2. 데이터 변환

- 입력: `learning/teacher_to_episodes.py`가 만든 에피소드 폴더. 폴더마다 `episode.json`, `frames.jsonl`, `images/`가 있습니다.
- 원본: `~/waffle_mpx/learning_runs/logicat-data/teacher-<seed>/` (seed 601–606, 300회)
- LeRobot 데이터셋 형식으로 바꾸는 스크립트를 `learning/`에 추가합니다.
  - 관측: D435 RGB 이미지, 관절 상태(joint1~4, gripper)
  - 행동: joint1~4 목표각과 gripper (`learning/actions.py`의 `NAMES`)
  - 과제 문장: `episode.json`의 `instruction`
- **완료 기준:** LeRobot 로더로 프레임 수와 에피소드 수가 원본과 일치함.

### 3. 파인튜닝

- `smolvla_base`에서 시작해 변환한 데이터로 학습합니다.
- action chunk 길이는 기본값에서 시작합니다. 네트워크 지연을 흡수할 수 있도록 길이를 기록해 둡니다.
- **완료 기준:** 체크포인트와 학습 손실 기록을 남김.

### 4. Isaac 평가

- 기존 평가기에 SmolVLA 컨트롤러를 추가합니다. 물리 조건은 다른 컨트롤러와 동일하게 맞춥니다.
- 32회 이상, 기준선과 같은 seed 8601로 평가합니다.

| 시험 | 조건 | 기준선 (기존 color 정책) |
|---|---|---|
| clean | 주차 오차 없음 | 30/32 |
| park | `--base-noise 0.02 5` | 13/32 |
| 언어 의존성 | 같은 배치에서 red/blue 교대, 빈 문장이나 무의미한 문장 | — |

- **완료 기준:** 결과 JSON과 표를 `docs/vla-architecture-comparison.md`에 추가함.

### 5. 원격 추론 (실물 단계)

- Pi 4: 압축 이미지를 5~10Hz로 발행하고, 관절 상태를 발행하고, 받은 chunk를 순서대로 실행합니다.
- 노트북: 추론 결과를 `learning/ros_policy.py` 경로로 발행합니다.
- 추론 주기와 왕복 지연을 측정합니다.

## 규칙

- 단계마다 따로 커밋합니다.
- 장면 차이는 실측하지 않고 도메인 랜덤화로 다룹니다.
- 클라우드 GPU는 쓰지 않습니다.
