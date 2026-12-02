# SmolVLA 언어 분기 지시서

작성일: 2026-12-01 (개정). 방안 2(SmolVLA + VLM)를 **분기 구조**로 구현하기로 결정했습니다. 이 문서는 다음 세션이 그대로 따라 할 작업 지시입니다. [SmolVLA 도입 지시서](smolvla-instructions.md) 1~2단계(환경, 데이터 변환)가 끝난 뒤 시작합니다.

> **2026-12-02 정정:** 처음 설명은 "가중치가 같으면 행동 경로의 중간 출력에 원본 뒤쪽 층을 이어 붙일 수 있다"고 가정했습니다. 이 가정은 틀렸습니다. 가중치가 같은 것은 필요조건일 뿐이고, **같은 입력을 같은 방식으로 계산할 때만** 이어집니다. SmolVLA는 VLM에 다른 입력을 넣고, 같은 입력도 다르게 계산합니다(아래 "구조"의 차이표). 그래서 구조를 "기존(D)"과 "제안(A3)"으로 나눠 다시 적었고, A3는 이후 **가중치 공유형**이라 부릅니다. 근거와 수치는 [예비 결과 분석](smolvla-branch-analysis.md)에 있습니다.

## 결정 사항과 근거

### 모델
- **행동:** `lerobot/smolvla_base` (약 4.5억 파라미터). 8GB에서 추론과 파인튜닝이 모두 되는 VLA 중 사전학습과 LeRobot 지원이 가장 탄탄합니다.
- **언어:** SmolVLA 안의 VLM 앞쪽 층 **가중치**를 공유하고, 원본 SmolVLM2의 뒤쪽 층과 LM head를 다시 붙입니다. 행동 경로의 **계산 결과**까지 공유하는 방식(기존 D)은 예비 결과에서 언어가 무너져, 언어 경로는 앞쪽을 원본 방식으로 다시 계산합니다(제안 A3).
- **탈락:** OpenVLA 7B, pi0 3.3B, GR00T N1.5 3B. 추론은 8GB에 겨우 들어가도 파인튜닝이 불가해 손목 카메라·재활용품에 맞출 수 없습니다.
- **2순위:** SmolVLA 성능이 부족하면 1B 이하 VLA(VLA-Adapter, MiniVLA)를 비교합니다.

### 하드웨어 (2026-12-01 확인)
- RTX 5060 Laptop, VRAM 8GB / RAM 30GB, 스왑 2GB / Core Ultra 9 275HX 24코어
- 클라우드 GPU 없음. 노트북 두 대 연결 학습은 하지 않습니다(Wi-Fi 연결이라 통신이 병목).

### 출력 형식
- OpenMANIPULATOR-X로 사전학습된 VLA는 없습니다. SmolVLA는 SO-100/101(Dynamixel 계열 저가 팔, 관절 위치 제어)로 사전학습되어 가장 가깝습니다.
- 행동은 `learning/actions.py`의 관절 위치 절대값을 그대로 씁니다. 손끝 이동량 형식으로 바꾸지 않습니다.
- 베이스 이동 2차원은 이번 범위에서 뺍니다. **팔 5차원(joint1~4, gripper)만** 출력합니다. 베이스는 기존 주행 스택이 맡습니다.

### 분기 구조를 택한 이유
- 공학적 이득: 별도 모델 두 개를 돌리면 비전 인코더, connector, 텍스트 앞쪽 N층이 GPU에 두 번 올라갑니다. 분기 구조는 이 중복을 한 번만 올려 VRAM을 줄입니다. N = 16으로 확인한 뒤 파라미터 수로 계산하면 약 3.03억 파라미터, bf16 약 0.56GB입니다(활성값 제외, 실측은 5단계).
- 현재 구성은 별도 모델로도 8GB에 들어가므로 필수 조건은 아닙니다. 다만 Isaac Sim과 GPU를 함께 쓰거나, 해상도·chunk 길이·모델 크기를 늘릴 때 이 여유가 쓰입니다.
- 대신 질문 자체에 의미가 있습니다. **"VLA로 잘라 쓴 VLM의 중간 표현에 원본 뒤쪽 층을 다시 붙이면, 추가 학습 없이 언어 능력이 살아나는가?"**
  - 처음에는 "VLM이 동결돼 있으니 동결과 재조립만으로 된다"고 봤습니다. 가중치가 동결된 것은 맞지만, SmolVLA는 입력 형식과 계산 방식이 원본과 달라 중간 표현 자체가 원본과 다릅니다. 예비 답은 **"SmolVLA에서는 아니오"**이고, 원인은 이미지 특수 토큰 누락, √960 임베딩 스케일, 양방향 attention입니다(4단계에서 정량 확정).
- 결과가 나빠도 "VLA 입력 형식이 원본 뒤쪽 층과 얼마나 안 맞는지"를 잰 분석 결과로 남습니다.
- 미션 경로에서 제안 구조(A3)가 별도 모델보다 나은 점은 VRAM뿐입니다. 품질과 계산량은 같습니다.
- 그래서 **미션 수행 경로는 별도 모델 방식으로도 언제든 대체할 수 있게** 만듭니다. 분기 결과가 나빠도 프로젝트가 멈추지 않아야 합니다.

## 구조

### 기존 구조 (D): 계산 결과까지 공유 — 예비 결과에서 실패

```
이미지·지시문·관절 상태 → [SmolVLA 입력 형식] → VLM 층 0~15 (1번 계산) ─┬─→ 행동 출력단 → 행동 chunk ✅
                                                                      └─→ 원본 층 16~31 → LM head → 문장 ❌
```

행동 경로가 만든 16층 출력은 SmolVLA 방식으로 계산된 값이라, 원본 뒤쪽 층이 처음 보는 분포입니다.

### 제안 구조 (A3, 가중치 공유형): 가중치만 공유, 언어는 따로 계산

```
이미지·지시문·관절 상태 ─┬─→ [SmolVLA 입력 형식] → VLM 층 0~15 (계산 1) → 행동 출력단 → 행동 chunk ✅
                        │                          ┊ 같은 가중치 (GPU에 1벌)
                        └─→ [원본 입력 형식]    → VLM 층 0~15 (계산 2) → 원본 층 16~31 → LM head → JSON ✅
                             (언어 필요할 때만)
```

- 언어 경로는 별도 SmolVLM2를 돌리는 것과 계산이 같습니다. 같은 입력에서 생성 문장이 fp32·bf16 모두 똑같았습니다(`learning/smolvla/compare_separate.py`).
- 원본 입력 형식은 이미지 특수 토큰 포함, 임베딩 스케일 없음, causal attention, 상태 토큰 없음입니다. 이미지는 64토큰 한 장이어도 되고, RoPE는 10k 그대로 써도 됩니다(`FrontConfig(image_format="smolvla_special", embed_scale=False, attention="causal", use_state=False)`).

### SmolVLA와 원본의 차이

| 종류 | 항목 | SmolVLA | 원본 | 언어에 주는 영향 (예비, 이미지 1~2장) |
|---|---|---|---|---|
| 입력이 다름 | 이미지 특수 토큰 | 없음 | 있음 | **무너짐** |
| | 이미지 토큰 | 1장 64토큰 | 타일 + 전체 이미지 | 거의 없음 |
| | 프롬프트 | 지시문 + 줄바꿈, 48토큰 패딩 | 채팅 템플릿 | 따로 재지 않음 |
| | 상태 토큰 | 끝에 1개 | 없음 | 앞쪽 표현은 같고, 예측 위치만 바뀜 |
| 계산이 다름 | 임베딩 스케일 | ×√960 | 없음 | **무너짐** (층별 상대 update 0.63 → 0.10) |
| | attention | 이미지·프롬프트 양방향 | causal | **무너짐** (16층 cos 0.48) |
| | RoPE 주기 | 10,000 | 100,000 | 거의 없음 (16층 cos 0.99) |

### 공통

- 행동 경로는 SmolVLA와 완전히 같게 둡니다.
- 언어 경로는 재질 판정과 결과 보고에만 씁니다. 물체당 관측 자세에서 1회, 놓은 뒤 1회 부르고, 제어 루프 안에서는 부르지 않습니다.
- 출력은 JSON `{material: plastic|paper|can, target_id}`로 제한하고, 코드가 이를 SmolVLA 과제 문장으로 바꿉니다.

## 확인해야 할 전제

| 전제 | 확인 방법 | 깨지면 |
|---|---|---|
| SmolVLA 사전학습 때 VLM이 동결됨 (공유 층이 원본과 같아야 뒤쪽 층을 이어 붙일 수 있음) | 1단계 가중치 비교 | 분기 중단, 별도 모델 방식 |
| **(추가)** 행동 경로가 VLM에 원본과 같은 입력을 같은 방식으로 넣음 (계산 결과를 공유하려면 필요) | 1단계 C 코드 대조, 3단계 이후 예비 관찰 | **깨짐.** 계산 결과 공유(D)는 포기하고 가중치만 공유(A3) |
| 비교 대상 원본이 SmolVLA가 실제로 쓴 SmolVLM2 체크포인트와 같음 | `smolvla_base` 설정의 VLM 이름 확인 | 해당 체크포인트로 바꿔 비교 |
| 파인튜닝 기본값이 행동 출력단만 학습 (`train_expert_only`) | LeRobot 설정 확인 | 설정을 명시적으로 고정 |
| `smolvla_base`에 뒤쪽 층·LM head가 없음 | 체크포인트 키 목록 | 있으면 그대로 사용 |
| SmolVLA prefix attention 방식 (양방향인지 causal인지) | 코드 확인 | 4단계 원인 분석에 반영 |

**파인튜닝 규칙:** 우리 데이터로 학습할 때도 VLM은 얼리고 행동 출력단(과 상태 projection)만 학습합니다. VLM 앞쪽 층이 바뀌면 원본 뒤쪽 층과 이어지지 않습니다. LoRA로 VLM을 조정하는 것도 이 지시서 범위에서는 하지 않습니다.

## 작업 단계

### 1. 가중치와 구조 확인

- `smolvla_base`의 VLM 층 수 N과 원본 SmolVLM2의 전체 층 수를 기록합니다.
- 비전 인코더, connector, 텍스트 앞쪽 N층의 가중치를 원본과 텐서 단위로 비교합니다.
- SmolVLA forward에서 prefix(이미지, 지시문, 상태) attention mask가 어떻게 만들어지는지 코드 위치와 함께 기록합니다.
- 이미지 전처리 차이(SmolVLA: 전체 이미지 1장, 64토큰 / SmolVLM2: 타일 분할 여부)를 기록합니다.
- **완료 기준:** 공유 가중치가 원본과 일치함을 확인하고, 위 차이점을 이 문서에 표로 추가함. 가중치가 다르면 중단하고 보고합니다.

#### 1단계 결과 (완료, [계획서](smolvla-weight-check-plan.md))

A. 메타데이터 조회 (2026-12-01, `tools/safetensors_header.py`)

| 항목 | `lerobot/smolvla_base` (rev 5e8d12a) | `SmolVLM2-500M-Video-Instruct` (rev 4cde9d2) |
|---|---|---|
| config의 VLM 이름 | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` | — |
| 텍스트 층 수 | 16 (`num_vlm_layers: 16`, 층 0~15) | 32 (층 0~31) |
| 비전 인코더 | 있음 (192 키) | 있음 (192 키) |
| connector, embed_tokens | 있음 | 있음 |
| 마지막 norm, lm_head | **있음** (`text_model.norm`, `lm_head`) | 있음 |
| 원본에만 있는 키 | — | 144개 = 텍스트 층 16~31 |
| dtype | VLM 부분 BF16 | F32 |
| shape | 공유 키 345개 모두 원본과 같음 | |
| 학습 설정 (config) | `train_expert_only: true`, `freeze_vision_encoder: true`, `train_state_proj: true` | |

- 키 이름 대응: SmolVLA 키 = `model.vlm_with_expert.vlm.` + 원본 키. 층 번호는 그대로입니다.
- SmolVLA가 원본의 앞쪽 16층을 잘라 쓴 구조가 확인됐습니다. N = 16입니다.
- `smolvla_base`에 `lm_head`와 마지막 norm이 남아 있지만, 원래 32층 출력용입니다. 16층 출력에 바로 쓰면 안 되며, 분기에는 원본의 층 16~31을 함께 붙여야 합니다.
- config의 `train_expert_only: true`는 파인튜닝 기본값입니다. 사전학습 때 VLM이 동결됐다는 증거는 아니므로 B(값 비교)에서 확인합니다.
- dtype이 다르므로 B에서는 원본 F32를 BF16으로 바꾼 뒤 비교합니다. 동결된 가중치라면 BF16 변환 후 완전히 일치해야 합니다.

B. 가중치 값 비교 (2026-12-01, `tools/compare_vlm_weights.py`, 두 파일 모두 Hub의 SHA256과 일치 확인)

| 모듈 | 텐서 수 | 완전 일치 | 최대 절대 오차 (F32 원본 기준) |
|---|---|---|---|
| 비전 인코더 (embeddings, 층 0~11, post_layernorm) | 197 | 197 | 0 |
| connector | 1 | 1 | 0 |
| embed_tokens | 1 | 1 | 0 |
| 텍스트 층 0~15 | 144 | 144 | 0 |
| 마지막 norm, lm_head | 2 | 2 | 0 |
| **합계** | **345** | **345** | **0** |

- **결론: 공유 가중치가 원본과 비트 단위로 같습니다.** `smolvla_base`의 VLM 부분은 사전학습 동안 바뀌지 않았습니다.
- **(2026-12-02 정정)** 처음에는 여기서 "원본 층 16~31을 이어 붙이는 전제가 성립한다"고 적었는데, 가중치가 같다는 것만으로는 부족합니다. 원본 입력을 원본 방식으로 계산할 때만 이어지며(3단계 검증), SmolVLA 행동 경로의 계산 결과는 아래 C의 차이 때문에 이어지지 않습니다.
- 원본 F32 값이 BF16으로 정확히 표현되는 값이라 변환 오차도 0입니다. 원본이 BF16으로 학습된 뒤 F32로 저장된 것으로 보입니다(추정).
C. 입력·연산 방식 차이 (2026-12-01, 코드 대조)

출처: LeRobot `aa2cdaef` (`policies/smolvla/modeling_smolvla.py`, `smolvlm_with_expert.py`, `common/vla_utils.py`), transformers v4.57.1 (`smolvlm`, `llama`), SmolVLM2 체크포인트 `4cde9d2`의 config·preprocessor 설정.

| 항목 | SmolVLA (`smolvla_base` 설정) | 원본 SmolVLM2 | 코드 위치 (SmolVLA) |
|---|---|---|---|
| **RoPE 기준 주기** | **10,000** (`apply_rope` 기본값, 인자로 바꾸지 않음) | **100,000** (`rope_theta`) | `smolvlm_with_expert.py:42, 273, 336` |
| **임베딩 스케일** | 이미지·언어 임베딩에 **√960 ≈ 31 곱함** | 곱하지 않음 | `modeling_smolvla.py` `embed_prefix` |
| attention | 이미지+언어 **양방향**, 상태 토큰은 전체를 보고 앞쪽은 상태를 못 봄 (`att_masks` 0…0,1 → `make_att_2d_masks`) | causal | `modeling_smolvla.py` `embed_prefix`, `vla_utils.py:60` |
| position ids | `cumsum(pad_masks) - 1` (패딩 건너뜀) | 0부터 연속 | `modeling_smolvla.py:761, 800` |
| 이미지 크기 | 512×512로 비율 유지 리사이즈, **왼쪽·위쪽 검은 패딩** | 긴 변 기준 리사이즈, 512 타일로 분할 + 전체 이미지 (`do_image_splitting: true`) | `modeling_smolvla.py` 이미지 전처리, `vla_utils.py:218` |
| 이미지 토큰 수 | 카메라당 64 (분할 없음) | 타일당 64 × (타일 수 + 1) | |
| 이미지 정규화 | [0,1] → [-1,1] | mean 0.5, std 0.5 → [-1,1] (같음) | |
| 이미지 특수 토큰 | 없음 (`add_image_special_tokens: false`) | `<fake_token_around_image>`, 타일 위치 토큰, `<global-img>` | |
| 채팅 템플릿 | 없음. 지시문 끝에 줄바꿈, 48토큰까지 오른쪽 패딩 | `User:` / `Assistant:` 템플릿 | `processor_smolvla.py` |
| 상태 토큰 | prefix 끝에 1개 (`state_proj`) | 없음 | |
| 앞쪽 층 뒤 norm | 16층 출력에 `text_model.norm` 적용 | 32층 뒤에만 적용 | `smolvlm_with_expert.py:519` |
| 행동 토큰과의 관계 | VLM 층과 expert 층이 KV를 나눠 씀 (`cross_attn`, 2층마다 self-attn). VLM 토큰은 행동 토큰을 보지 않음 | — | `smolvlm_with_expert.py` `forward_cross_attn_layer` |

- RoPE 구현 방식(앞뒤 절반 회전)은 transformers `rotate_half`와 같고, 기준 주기만 다릅니다.
- **가장 큰 발견:** VLM 가중치는 그대로지만, SmolVLA는 원본과 다른 RoPE 주기와 임베딩 스케일로 이 가중치를 돌립니다. 그래서 SmolVLA가 만드는 16층 출력은 원본이 같은 층에서 내던 분포와 다를 가능성이 큽니다(추정). 행동 출력단은 이 분포에 맞춰 학습됐습니다.
- **분기 구조에 주는 영향:**
  - 분기 hook은 16층 출력을 `text_model.norm` **적용 전**에 꺼내야 합니다. 원본 층 16은 norm 전 hidden state를 받습니다.
  - 원본 층 16~31은 RoPE 100,000으로 돌려야 합니다. 앞쪽 KV cache는 10,000으로 만들어졌으므로, 뒤쪽 층에서 이어 붙일 때 두 주기가 섞입니다. 뒤쪽 층은 자기 KV만 만들므로 연산상 문제는 없지만, 표현이 맞을지는 4단계에서 잽니다.
  - 이미지 분할 시 원본 타일 수는 입력 해상도에 따라 다릅니다. 정확한 토큰 수는 3단계에서 원본 프로세서로 확인합니다.
- **4단계 실험 변경:** 구성 A→D 사이에 RoPE 주기와 임베딩 스케일을 별도 단계로 넣어야 합니다(아래 4단계 표 참조).

### 2. 분기 모듈 작성

- `learning/smolvla_branch.py`를 추가합니다.
- 원본 SmolVLM2를 `transformers`로 불러와 뒤쪽 층, 마지막 정규화 층, LM head만 남깁니다. 층 구조는 새로 만들지 않고 원본 것을 씁니다.
- 새로 짜는 연결 부분:
  1. SmolVLA forward 중간에서 N번째 층 출력(VLM 토큰만, 행동 토큰 제외)을 꺼내는 hook
  2. position ids, attention mask, 앞쪽 층 KV cache를 원본 뒤쪽 층 형식에 맞춰 넘기기
  3. N층부터 이어서 토큰을 하나씩 만드는 생성 루프 (`generate()`는 처음부터 계산하므로 쓰지 않음)
- 언어 경로를 켜고 끄는 옵션을 둡니다. 꺼져 있으면 SmolVLA 단독과 동작이 같아야 합니다.
- **완료 기준:** 같은 관측으로 행동 chunk와 JSON 문장을 각각 얻을 수 있음.

#### 2단계 결과 (2026-12-01, `learning/smolvla_branch.py`)

- 앞쪽: SmolVLA의 `vlm_with_expert.forward`를 prefix만 넣어 그대로 부르고, `text_model.norm`의 forward hook으로 norm **전** 16층 출력을 꺼냅니다. `use_cache=True`로 불러야 SmolVLA prefix 계산과 같은 경로(모든 층 self-attention)를 탑니다.
- 뒤쪽: 원본 safetensors에서 층 16~31, norm, lm_head만 읽어 transformers `LlamaDecoderLayer`로 만듭니다. RoPE는 원본 설정(100,000)을 씁니다. 추가 VRAM은 약 0.25B 파라미터 분량입니다(bf16 약 0.5GB, 추정).
- 4단계용 옵션 `FrontConfig`: 앞쪽 RoPE 주기, 임베딩 스케일, attention 방식, 상태 토큰 on/off.
- 생성 루프: 처음에는 KV cache 없이 구현했고(`generate_nocache`, 검증용으로 남김), 2026-12-02에 앞쪽·뒤쪽 층 전체에 KV cache를 넣었습니다(`generate`). 두 경로의 생성 문장이 같음을 테스트로 확인했고, 언어 1회 지연이 1.31초에서 0.60초로 줄었습니다.
- JSON 파싱(`parse_material`)과 과제 문장 변환(`material_to_task`)도 같은 파일에 있습니다.

### 3. 연결 코드 검증

- 원본 SmolVLM2 입력 형식(원본 전처리, causal mask, 상태 토큰 없음)으로 앞쪽 층을 돌린 뒤 분기 모듈의 뒤쪽 층에 넘깁니다.
- 원본 모델을 처음부터 끝까지 돌린 logits와 비교합니다.
- **완료 기준:** 수치 오차 안에서 일치함. 이것은 연결 코드(hook, KV cache, position ids)가 맞는지만 확인하는 단계입니다.

#### 3단계 결과 (2026-12-01, `tests/test_branch_equivalence.py`, 4개 모두 통과)

| 검사 | 내용 | 결과 |
|---|---|---|
| 뒤쪽 층 연결 | 원본 전체 실행 vs 원본 층 0~15 출력 → 분기 뒤쪽 층 (원본 전처리, 876토큰, fp32) | logits 최대 차이 **0**, argmax 100% 일치 |
| 앞쪽 층 (원본 설정) | SmolVLA 층 0~15를 RoPE 100k·스케일 없음·causal로 돌린 16층 출력 vs 원본 (fp32) | 상대 오차 **7.4e-7** |
| prefix 구성 | 분기의 SmolVLA 방식 prefix vs SmolVLA `embed_prefix` | 임베딩·마스크 완전 일치 |
| 행동 경로 | 분기를 붙이고 한 번 돌린 뒤 같은 noise로 행동 chunk | 붙이기 전과 완전 일치 |

- 연결 코드(hook 위치, position ids, mask, 앞뒤 RoPE)는 맞습니다. 이후 품질 차이는 구현 오류가 아니라 입력 형식 차이로 볼 수 있습니다.

**4단계 전 예비 관찰 (이미지 1장, 정량 평가 아님)**

`learning/hf-sim-motion.png`(그래프 이미지)에 "Describe this image in one sentence." 질문, 채팅 템플릿 포함, greedy 24토큰.

| 구성 | 출력 |
|---|---|
| A. 원본 모델 그대로 | 그래프를 비교하는 이미지라고 맞게 설명 |
| 원본 모델 + SmolVLA 방식 이미지 임베딩 (64토큰, 특수 토큰 없음) | 곧바로 `<end_of_utterance>`만 반복 |
| B (분기, 원본 RoPE·스케일 없음·causal·상태 없음) | `AssAssAss…` |
| B2 (RoPE 10k) | `In One Sentence:` 반복 |
| B3 (+√960 스케일) | `::::::ededed…` |
| C (+SmolVLA attention) | `::::: 3333…` |
| D. SmolVLA 그대로 | 의미 없는 토큰 반복 |

이미지 형식 옵션 2개를 추가해 다시 돌린 결과입니다(`learning/smolvla/probe_formats.py` → `learning/smolvla/probe-formats-hf-sim-motion.json`). 모두 분기 경로이며, `original/orig`는 원본 모델과 logits가 일치함을 테스트로 확인했습니다.

| 앞쪽 설정 \ 이미지 형식 | original (타일, 특수 토큰, 템플릿) | smolvla_special (64토큰 + 특수 토큰) | smolvla (64토큰, SmolVLA 그대로) |
|---|---|---|---|
| orig (RoPE 100k, 스케일 없음, causal, 상태 없음) | ✅ 맞는 설명 | ✅ 맞는 설명 | ❌ `AssAss…` |
| RoPE 10k | ✅ 맞는 설명 | ✅ 맞는 설명 (orig와 같은 문장) | ❌ `In One Sentence:` 반복 |
| RoPE 10k + √960 스케일 | ❌ | ❌ | ❌ |
| … + SmolVLA attention | ❌ | ❌ | ❌ |
| … + 상태 토큰 (= SmolVLA 계산 그대로) | ❌ | ❌ | ❌ |
| RoPE 10k + SmolVLA attention (스케일 없음) | ❌ `Image Text` 반복 | ❌ `() ()` 반복 | ❌ |
| RoPE 10k + attention + 상태 (스케일 없음) | ❌ | ❌ | ❌ |

- **언어를 무너뜨리는 요소 3개** (1장 관찰): ① 이미지 특수 토큰 없음, ② √960 임베딩 스케일, ③ 이미지·프롬프트 양방향 attention. 셋 중 하나만 있어도 무너집니다.
- **RoPE 10k는 영향이 거의 없습니다.** 타일 분할도 필수가 아닙니다(64토큰 한 장 + 특수 토큰으로 충분).
- SmolVLA 행동 경로의 실제 계산(D)에는 ②와 ③이 모두 들어 있습니다. 그래서 **행동 경로의 16층 출력을 그대로 받아 쓰는 분기(원래 설계)는 언어가 살아나기 어렵다**고 봅니다(추정, 4단계 정량 평가로 확정).
- **대안: 가중치만 공유하고 계산은 따로 하기.** 언어를 부를 때만 같은 SmolVLA 층(같은 가중치)으로 앞쪽을 한 번 더 돌리되, 입력은 원본 형식(특수 토큰, 스케일 없음, causal)으로 넣습니다. 이 방식은 지금 모듈에서 `FrontConfig(image_format="smolvla_special" 또는 "original", embed_scale=False, attention="causal", use_state=False)`로 이미 됩니다.
  - VRAM: 비전 인코더와 앞쪽 16층을 공유하므로 별도 모델보다 절약하는 양은 원래 설계와 같습니다.
  - 계산: 행동 경로와 공유하지 않지만, 언어는 물체당 2회만 부르므로 부담이 작습니다.
  - 품질: 원본 모델과 같습니다(`original/orig`는 원본과 logits 일치).
  - 원래 연구 질문("VLA 중간 표현에서 언어가 살아나는가")은 이 1장 관찰로는 "아니오"에 가깝습니다. 4단계 정량 평가로 확정합니다.
- 재활용품 이미지와 재질 질문으로 정량 평가하기 전까지는 결론을 확정하지 않습니다.

### 4. 입력 형식 차이 분석 (핵심 실험)

원본 입력에서 SmolVLA 입력으로 하나씩 바꾸며 재질 분류 정확도가 얼마나 떨어지는지 잽니다.

| 구성 | 이미지 | RoPE (앞쪽 층) | 임베딩 스케일 | attention | 상태 토큰 |
|---|---|---|---|---|---|
| A. 원본 | 원본 전처리 | 100,000 | 없음 | causal | 없음 |
| A2 | SmolVLA 전처리 + 원본 이미지 특수 토큰 | 100,000 | 없음 | causal | 없음 |
| A3 | SmolVLA 전처리 + 원본 이미지 특수 토큰 | 10,000 | 없음 | causal | 없음 |
| B | SmolVLA 전처리 | 100,000 | 없음 | causal | 없음 |
| B2 | SmolVLA 전처리 | 10,000 | 없음 | causal | 없음 |
| B3 | SmolVLA 전처리 | 10,000 | √960 | causal | 없음 |
| C | SmolVLA 전처리 | 10,000 | √960 | SmolVLA 방식 | 없음 |
| D. SmolVLA 그대로 | SmolVLA 전처리 | 10,000 | √960 | SmolVLA 방식 | 있음 |

| E1 | 원본 전처리 | 10,000 | 없음 | SmolVLA 방식 | 없음 |
| E2 | SmolVLA 전처리 + 원본 이미지 특수 토큰 | 10,000 | √960 | causal | 없음 |

(RoPE·스케일 단계는 1단계 C 결과로, A2·A3·E1·E2는 예비 관찰 결과로 추가했습니다. 모든 구성은 `FrontConfig`와 `probe_formats.py`의 설정으로 바로 돌릴 수 있습니다. A3는 "가중치만 공유하고 계산은 따로" 하는 대안의 후보입니다.)

- 재질 분류 질문은 고정 프롬프트 1개로 하고, JSON 파싱 실패도 오답으로 셉니다.
- **완료 기준:** 표에 정확도를 채우고, 어느 차이가 품질을 가장 떨어뜨리는지 한 줄로 결론을 적음.

### 5. 기준선 비교

같은 이미지 세트로 비교합니다.

| 구성 | 재질 정확도 | VRAM (SmolVLA 포함) | 지연 |
|---|---|---|---|
| 분기 구조 (구성 D) | | | |
| 별도 SmolVLM2-500M (원본 입력) | | | |
| SmolVLA 중간 특징 + 선형 분류기 | | | — |
| SmolVLA 단독 | — | | |

- 선형 분류기는 N층 출력(이미지 토큰 평균)에 로지스틱 회귀를 붙여, 학습/평가 이미지를 나눠 잽니다. 분기 구조가 이보다 낫지 않으면 언어 출력의 의미가 약합니다.
- 이미지: 손목 카메라 시점의 재활용품(플라스틱·종이·캔, 구겨진 것 포함). 실물 사진과 Isaac Sim 렌더링을 나눠 기록합니다. 실물 사진이 아직 없으면 렌더링으로 먼저 하고 그렇게 적습니다.
- **완료 기준:** 표를 이 문서에 추가하고, 미션 경로에 분기 구조와 별도 모델 중 무엇을 쓸지 결정함.

### 6. 행동 경로 확인

- 분기 모듈을 붙인 상태로 Isaac 평가를 돌려 SmolVLA 단독과 성공률이 같은지 확인합니다.
- ACT를 같은 데이터·같은 seed로 학습해 기준선으로 둡니다(LeRobot 기본 정책).
- 평가는 [도입 지시서](smolvla-instructions.md) 4단계 조건(seed 8601, 32회 이상, clean/park)을 따릅니다.
- **완료 기준:** SmolVLA 단독, 분기 부착, ACT의 성공률 표를 추가함. 분기 부착과 단독은 차이가 없어야 합니다.

## 공정 비교 규칙

- 같은 데이터와 train/held-out 분할, 같은 학습 예산(스텝 수 또는 시간, 어느 쪽인지 기록), 같은 평가 seed를 씁니다.
- 학습 seed를 2~3개 돌려 평균과 편차를 적습니다. 한 번 돌린 결과로 작은 차이를 판단하지 않습니다.
- 수치는 실측만 표에 넣고, 추정은 "추정"으로 표시합니다.

## 판단 기준

- 1단계에서 가중치가 다르면 분기를 중단하고 별도 모델 방식으로 갑니다.
- 5단계에서 분기 구조가 별도 모델보다 크게 낮으면, 미션 경로는 별도 모델로 하고 분기는 4단계 분석 결과로만 남깁니다. 허용 차이는 결과를 보고 정합니다.

## 규칙

- 단계마다 따로 커밋합니다.
- 장면 차이는 실측하지 않고 도메인 랜덤화로 다룹니다.
- 클라우드 GPU는 쓰지 않습니다.
