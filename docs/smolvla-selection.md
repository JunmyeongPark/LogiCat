# VLA 모델 선정: SmolVLA

작성일: 2026-12-02. 재활용품 pick-and-place 미션에 쓸 VLA로 **SmolVLA**(`lerobot/smolvla_base`, 약 4.5억 파라미터)를 선정한 근거를 정리합니다. 구현은 [SmolVLA 도입 지시서](smolvla-instructions.md)와 [분기 지시서](smolvla-branch-instructions.md)를 따릅니다.

## 결론

- **SmolVLA를 쓴다.** 이 노트북에서 추론과 파인튜닝이 모두 되는 VLA 중 사전학습 규모, LeRobot 지원, 우리 로봇과의 유사성이 가장 낫습니다.
- 언어 출력(재질 판정)은 SmolVLA 안의 VLM 앞쪽 층을 공유하는 **분기 구조**로 붙입니다. 결과가 나쁘면 별도 SmolVLM2-500M으로 대체합니다.
- 2순위는 1B 이하 VLA(VLA-Adapter, MiniVLA), 비-VLA 기준선은 ACT입니다.

## 제약 조건

| 항목 | 값 |
|---|---|
| GPU | RTX 5060 Laptop, **VRAM 8GB** |
| RAM / CPU | 30GB (스왑 2GB) / Core Ultra 9 275HX 24코어 |
| 클라우드 GPU | 없음 |
| 로봇 | TurtleBot3 Waffle + OpenMANIPULATOR-X. 팔 출력은 joint1~4 + gripper 관절 위치(`learning/actions.py`) |
| 미션 | 손목 카메라로 재활용품(플라스틱·종이·캔, 구겨진 것 포함) 재질 판정 후 pick-and-place |

8GB에서 문제는 계산 속도보다 **VRAM 용량**입니다. VRAM이 모자라면 느려지는 게 아니라 아예 실행되지 않습니다. 학습은 gradient와 optimizer 상태까지 올려야 해서 추론보다 몇 배 더 듭니다.

## 근거 1: 8GB에 들어가는가

![후보 모델별 추론·학습 VRAM과 8GB 한계](figures/vla-vram-8gb.png)

> 공개 자료와 모델 카드 기반 **추정치**이며 이 노트북에서 실측한 값이 아닙니다. 학습 VRAM은 각 모델에서 가장 가벼운 현실적 방식(VLM 동결, LoRA, QLoRA 등) 기준입니다. 그림은 `python3 tools/plot_vla_vram.py`로 다시 만듭니다.

| 모델 | 크기 | 추론 | 학습 | 판정 |
|---|---|---|---|---|
| VLA-Adapter | 0.5B | 약 1.5GB | 약 5.5GB | 가능 |
| **SmolVLA** | 0.45B | 약 2GB | 약 6GB (VLM 동결) | **가능** |
| SmolVLA + 분기 언어 경로 | — | 약 2.5GB | 약 6GB | 가능 |
| SmolVLA + SmolVLM2-500M | — | 약 3GB | 약 6GB (VLM 내림) | 가능 |
| X-VLA / Evo-1 | 약 0.9B | 약 2.5GB | 약 7GB | 가능 |
| MiniVLA | 1B | 약 3GB | 약 7GB (LoRA) | 가능 |
| NORA | 3B | 약 4GB (4bit) | 약 10GB (QLoRA) | 학습 경계선 |
| GR00T N1.5 | 3B | 약 7GB | 약 16GB 이상 | 학습 불가 |
| pi0 | 3.3B | 약 7.5GB | 약 22GB (LoRA) | 학습 불가 |
| OpenVLA | 7B | 약 7GB (int4) | 약 27GB (LoRA) | 학습 불가 |

- 3B 이상은 추론은 양자화로 버틸 수 있어도 **파인튜닝이 안 됩니다.** 손목 카메라 시점과 재활용품에 맞출 방법이 없으니 사실상 탈락입니다.
- 노트북 두 대를 묶어도 해결되지 않습니다. 일반 분산 학습(DDP)은 GPU마다 모델 전체를 들고 있어 VRAM이 늘지 않습니다. 나눠 담는 방식(FSDP)은 합계 16GB라 여전히 부족하고, Wi-Fi 통신이 병목입니다.
- RAM 30GB로 CPU 오프로드를 하면 NORA급은 가능성이 있지만 느립니다.

## 근거 2: 작아도 성능이 밀리지 않는가

![SmolVLA 논문 벤치마크 성공률](figures/vla-benchmarks.png)

SmolVLA 논문에 보고된 성공률(%)입니다. 원문 확인은 [도입 지시서](smolvla-instructions.md)에서 했습니다.

| 벤치마크 | SmolVLA (0.45B) | pi0 (3.3B) | OpenVLA (7B) | ACT |
|---|---|---|---|---|
| LIBERO 평균 | **87.3** | 86.0 | 76.5 | — |
| Meta-World 평균 | **57.3** | 47.9~50.5 | — | — |
| SO-100 실물 | **78.3** | 61.7 | — | 48.3 |

- 7배 큰 pi0와 비슷하거나 앞섭니다. 특히 우리와 가장 비슷한 저가 팔(SO-100) 실물 실험에서 차이가 큽니다.
- 논문마다 학습 조건이 달라 숫자를 그대로 비교하면 안 됩니다. "작다고 성능을 포기하는 선택은 아니다"를 확인하는 용도로만 씁니다. 결정은 우리 Isaac 평가로 다시 확인합니다.
- GR00T, VLA-Adapter, MiniVLA는 이 논문의 비교 대상이 아니어서 직접 비교 수치가 없습니다.

## 근거 3: 우리 로봇에 맞는가

- OpenMANIPULATOR-X로 사전학습된 VLA는 찾지 못했습니다. 그래서 출력 형식을 바꿔 파인튜닝하기 쉬운 모델이 유리합니다.

| 모델 | 행동 형식 | 사전학습 로봇 | 우리 로봇과의 거리 |
|---|---|---|---|
| **SmolVLA** | 관절 위치, 최대 32차원 패딩 | SO-100/101 (Dynamixel 계열 저가 팔) | **가장 가까움**. 관절 위치를 그대로 출력 |
| OpenVLA, MiniVLA | 손끝 이동량 7개 (토큰) | Franka, WidowX 등 | 출력 형식 변환 필요 |
| pi0 | 연속 행동, 로봇별 설정 | 다양 | 형식은 맞출 수 있으나 학습 불가 |
| GR00T N1.5 | 로봇별 출력 설정 | 범용 | ROBOTIS가 연동 계획 중이나 학습 불가 |
| ACT | 관절 위치 | 사전학습 없음 | ROBOTIS OMX 공식 추론 모델 |

- ROBOTIS는 ROS 2와 LeRobot을 잇는 Physical AI Tools를 공개했고, OMX 데이터셋을 LeRobot 형식으로 올리고 있습니다. SmolVLA도 LeRobot 기본 정책이라 같은 도구 흐름에 들어갑니다.

## 근거 4: 구조가 우리 미션에 맞는가

VLM에 행동 출력을 붙이는 방식은 세 갈래입니다.

| 방식 | VLM 뒤쪽 층 | 행동 출력 | 대표 모델 |
|---|---|---|---|
| 행동 토큰화 | 유지 | LM head가 행동 토큰 예측 | OpenVLA, RT-2 |
| 병렬 행동 출력단 | 유지 | 별도 flow-matching 출력단 | pi0 |
| 중간 절단 | 제거 | 별도 flow-matching 출력단 | **SmolVLA**, GR00T N1 |

- SmolVLA는 SmolVLM2를 중간에서 잘라 연산과 VRAM을 줄이고, 행동을 덩어리(chunk)로 한 번에 내어 제어 주기를 높입니다. 노트북에서 추론하고 Raspberry Pi로 보내는 구성에서 통신 지연을 흡수하는 데 유리합니다.
- 대가로 언어 출력을 잃습니다. 재질 판정에는 언어 출력이 필요하므로 분기 구조나 별도 VLM으로 보완합니다([분기 지시서](smolvla-branch-instructions.md)).

## 남은 위험

| 위험 | 대응 |
|---|---|
| 모든 VRAM 수치가 추정치 | 도입 지시서 1단계에서 실측 |
| 손목 카메라·재활용품 데이터 없음 (현재 teacher는 전방 D435 + 색상 큐브) | Isaac teacher를 손목 카메라와 변형 물체로 확장 |
| VLM을 계속 얼려야 함 (분기 구조 전제) | 손목 시점 적응이 필요하면 별도 VLM 방식으로 전환 |
| SmolVLA가 ACT를 확실히 이기지 못할 수 있음 | 같은 데이터·seed로 ACT 기준선을 함께 평가 |

## 출처

- [SmolVLA 논문](https://arxiv.org/abs/2506.01844) · [SmolVLA 블로그](https://huggingface.co/blog/smolvla) · [smolvla_base](https://huggingface.co/lerobot/smolvla_base)
- [Fine-tune SmolVLA on SO-101 (Arm)](https://learn.arm.com/learning-paths/laptops-and-desktops/finetune-smolvla-lerobot/1-introduction/)
- [OMX: entry-level physical AI manipulator](https://discourse.openrobotics.org/t/omx-entry-level-physical-ai-manipulator/49901) · [OMY and Physical AI Tool](https://discourse.openrobotics.org/t/introduction-to-omy-and-physical-ai-tool/45027)
- [Isaac-GR00T](https://github.com/NVIDIA/Isaac-GR00T)
- 기존 문서: [VLA 방안 비교](vla-options-comparison.md)
