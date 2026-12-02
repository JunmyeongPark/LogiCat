# SmolVLA 실험 실행 안내

분기 관련 설명은 [분기 지시서](../../docs/smolvla-branch-instructions.md), 결과 해석은 [예비 결과 분석](../../docs/smolvla-branch-analysis.md)에 있습니다.

## 준비 (이미 되어 있음)

- 가상환경: `~/.venvs/smolvla` (Python 3.12, LeRobot `aa2cdaef`, torch cu132). Isaac Lab venv와 분리되어 있습니다.
- 체크포인트 (다시 받지 않음):
  - `~/.cache/logicat/ckpt/smolvla_base` (`lerobot/smolvla_base` @ 5e8d12a)
  - `~/.cache/logicat/ckpt/smolvlm2_500m_video_instruct` (`SmolVLM2-500M-Video-Instruct` @ 4cde9d2)
- 다른 컴퓨터에서 새로 만들 때:

```bash
uv venv -p 3.12 ~/.venvs/smolvla && VIRTUAL_ENV=~/.venvs/smolvla uv pip install "lerobot[smolvla] @ git+https://github.com/huggingface/lerobot@aa2cdaeffedf0919f8a9e3ca26fa21d5fdbb3cea" pytest
```

  체크포인트는 위 두 리비전을 Hugging Face에서 같은 폴더 이름으로 받습니다(`tools/safetensors_header.py` 참고).

모든 명령은 저장소 루트에서 실행합니다. `HF_HUB_OFFLINE=1`은 인터넷에 접속하지 않게 합니다.

## 1. 한 번에 돌리기

이미지 한 장과 질문을 주면 생성 비교와 층별 분석을 모두 돌리고, 결과를 `learning/smolvla/runs/<이미지 이름>/`에 저장합니다.

```bash
learning/smolvla/run_probe.sh learning/hf-sim-motion.png "Describe this image in one sentence."
```

재질 질문 예:

```bash
learning/smolvla/run_probe.sh 내사진.jpg "What material is this object: plastic, paper, or can? Answer in JSON like {\"material\": \"can\"}."
```

## 2. 따로 돌리기

생성 결과 비교 (이미지 형식 3개 × 앞쪽 설정 7개, 1분 안팎):

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/probe_formats.py 이미지 "질문" --out 결과.json
```

층별 분석 (`--format`은 original / smolvla_special / smolvla):

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/analyze_layers.py 이미지 "질문" --format smolvla_special --out 결과.json
```

분기 vs 별도 SmolVLM2 비교 (fp32·bf16, 같은 입력이면 문장이 같아야 함):

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/compare_separate.py 이미지 "질문"
```

가중치 공유형 vs 별도 SmolVLM2 실측 (VRAM, 지연, 출력; 이미지 여러 장, 몇 분):

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/bench_weight_shared.py 이미지1 이미지2 ... --question "질문" --out 결과.json
```

연결 검증 테스트 (5개, 30초 안팎):

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python -m pytest tests/test_branch_equivalence.py -s -q -p no:cacheprovider
```

VRAM·지연 측정:

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/bench_memory.py --out learning/smolvla/bench-memory.json
```

## 3. Isaac 데이터셋과 파인튜닝

손목 카메라로 콜라 캔을 집는 Isaac teacher 시연 생성, LeRobot 변환, 학습 명령은 [데이터셋 문서](../../docs/can-dataset-isaac.md)에 있습니다.

```bash
learning/smolvla/train.sh ~/waffle_mpx/learning_runs/logicat-data/can-v1-lerobot 출력폴더 --steps=20000 --batch_size=8
```

## 4. 코드에서 설정 바꾸기

앞쪽 설정은 `learning/smolvla_branch.py`의 `FrontConfig`로 정합니다.

| 필드 | 값 | 의미 |
|---|---|---|
| `image_format` | `"original"` / `"smolvla_special"` / `"smolvla"` | 원본 전처리 / 64토큰 + 특수 토큰 / SmolVLA 그대로 |
| `front_rope_base` | `10_000` / `100_000` | SmolVLA / 원본 RoPE 주기 |
| `embed_scale` | `True` / `False` | √960 곱함 (SmolVLA) / 안 곱함 (원본) |
| `attention` | `"smolvla"` / `"causal"` | 이미지·프롬프트 양방향 / 원본 |
| `use_state` | `True` / `False` | 상태 토큰 붙임 / 안 붙임 |

```python
from smolvla_branch import FrontConfig, SmolVLABranch
br = SmolVLABranch(policy, SMOLVLM2_DIR, FrontConfig(image_format="smolvla_special", embed_scale=False, attention="causal", use_state=False))  # A3
text = br.generate(batch)[0]
br.remove()  # 다 쓰면 떼기 (안 떼면 뒤쪽 층이 메모리에 남음)
```

`probe_formats.py`의 `SETTINGS` 목록에 항목을 추가하면 새 조합도 같이 비교됩니다.

## 주의

- GPU 8GB 기준입니다. 테스트와 분석 스크립트를 동시에 두 개 돌리면 메모리가 부족할 수 있습니다.
- 출력은 greedy 생성이라 같은 입력이면 항상 같습니다.
