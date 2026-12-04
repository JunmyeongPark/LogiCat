# Isaac 콜라 캔 집기 데이터셋 (손목 카메라, SmolVLA 파인튜닝용)

작성일: 2026-12-02. 손목 D435 URDF(LogiCat) 로봇이 바닥의 빨간 콜라 캔을 집어 드는 teacher 시연을 Isaac Sim 6.2에서 만들고, LeRobot 데이터셋으로 바꿨습니다. [구현 계획서](smolvla-implementation-plan.md)의 3단계(데이터 변환)에 해당합니다.

## 결과

| 항목 | 값 |
|---|---|
| teacher 시도 / 성공 | 240회 / 238회 (실패 2회: 캔이 2.6 cm만 올라감, 손가락 사이에서 미끄러진 것으로 추정) |
| LeRobot 데이터셋 | 성공 238 에피소드, 11,900 프레임, 10 fps, 44 MB (원본 폴더 294 MB) |
| 생성 시간 | 240회 38분, 에피소드당 약 9.6 s (RTX 5060 Laptop, 헤드리스, seed 1) |
| 위치 | `~/waffle_mpx/learning_runs/logicat-data/can-v1` (원본), `.../can-v1-lerobot` (LeRobot) — 저장소 밖 |

![시연 예시: 시작 · 접근 · 잡기 · 들기](img/can-dataset-examples.jpg)

## 데이터 형식

| 키 | 형태 | 내용 |
|---|---|---|
| `observation.images.wrist` | 영상 480 × 640 × 3 | 손목 D435 컬러 (정책 입력) |
| `observation.state` | float32 (5,) | joint1–4 (rad), gripper_left_joint (m) |
| `action` | float32 (5,) | 다음 스텝 관절 목표, 같은 순서·단위 (절대값) |
| `task` | 문자열 | `pick up the can` |

원본 폴더(`can-v1/episodes/ep_*`)에는 프레임 JPEG, 첫 프레임 정렬 뎁스(16비트 mm PNG), `data.npz`(state·action·timestamp), `meta.json`(캔 시작·끝 위치, 랜덤화 값, 성공 여부, 카메라 K, link5→카메라 변환)이 있습니다. 뎁스와 캔 위치는 바닥 물체 검출·분류 데이터로도 쓸 수 있습니다.

## 장면과 teacher

- **로봇:** `tools/export_urdf.py`로 만든 손목 구성 URDF(실측 관절 한계, 손목 브라켓, D435). 관절 drive는 `sim/evaluate_pick_place.py`와 같고, 손가락 충돌면에 고마찰 재질을 줬습니다. 손목 브라켓·D435 충돌 메시가 link5·손가락과 겹쳐 자기 충돌은 껐습니다.
- **캔:** 프로젝트3 에셋 `can_slim`과 같은 지름 53 mm, 높이 134 mm, 질량 11–18 g. 라벨은 빨간 바탕에 흰 물결 띠와 흰 글씨를 직접 그린 것입니다(상표 도안을 복제하지 않음). 색조와 물결 위상을 10에피소드마다 바꿉니다.
- **카메라:** URDF 장착 위치, 실물 컬러 내부 파라미터(fx = fy = 607 px, 640 × 480). D435 몸체 안쪽이 보이지 않게 가까운 클리핑을 4 cm로 둡니다.
- **시작 자세 = 집기 시작 자세 (시뮬에서 정함):** 관측 자세는 0.3–0.6 m 앞을 봐서, 팔이 닿는 거리(관절1 축에서 0.22–0.29 m)의 캔은 화면 맨 아래 jaw 뒤에 걸립니다. 그래서 차체가 다가간 뒤 쓰는 자세로 joint 0, −0.52, 0.46, 0.78 rad를 정했습니다. 카메라가 0.32 m 높이에서 71° 아래로 닿는 영역 중심을 봅니다. 그리퍼는 닫힘(관측 자세 규칙과 같음).
- **teacher (`sim/can_teacher_ik.py`):** 평면 IK로 (yaw, 거리, 높이, 도구 각도, 그리퍼) 공간에서 직선 보간합니다. 다가가며 열기 1.8 s → 접근 1.0 s → 닫기 0.7 s → 들기 1.0 s → 유지 0.5 s, 총 5 s(50프레임). 잡는 높이 7.5–10 cm, 도구 각도 0.45–0.72 rad(아래로).
- **성공 판정:** 캔이 3.5 cm 이상 올라가고 손가락 사이 7 cm 안에 있을 때.
- **랜덤화:** 바닥 회색 밝기·색조·거칠기, 돔·태양광 세기·방향·색, 캔 위치(거리 0.225–0.285 m, 방위 ±22°)·회전·질량, 시작 자세 잡음(σ 0.02–0.03 rad), 잡는 높이·각도.

## 실행

```bash
cd ~/LogiCat
# 1. URDF (LogiCat description 사용, AMENT_PREFIX_PATH에 LogiCat description을 먼저 둠)
python3 tools/export_urdf.py ~/waffle_mpx/simulation/wristcan/waffle_wrist.urdf
# 2. teacher 시연 (로봇 USD는 처음 한 번 변환해 urdf 옆 robot_usd/에 캐시)
~/IsaacLab/.venv/bin/python sim/can_teacher.py ~/waffle_mpx/simulation/wristcan/waffle_wrist.urdf \
    ~/waffle_mpx/learning_runs/logicat-data/can-v1 --episodes 240 --seed 1
# 3. LeRobot 데이터셋
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/to_lerobot.py \
    ~/waffle_mpx/learning_runs/logicat-data/can-v1 --root ~/waffle_mpx/learning_runs/logicat-data/can-v1-lerobot
# 4. 파인튜닝 (VLM 동결)
learning/smolvla/train.sh ~/waffle_mpx/learning_runs/logicat-data/can-v1-lerobot OUTPUT --steps=20000 --batch_size=8
```

`~/.venvs/smolvla`에 데이터셋 의존성(datasets, pandas, pyarrow, jsonlines, av 15)을 추가했습니다. torchcodec은 torch 2.15와의 호환을 확인하지 않아 넣지 않았고, 영상 디코딩은 `pyav`를 씁니다.

## 확인한 것

- IK·teacher 단위 시험 (`tests/test_can_teacher_ik.py`): IK→FK 왕복, 전 궤적 관절 한계 안, 도달 범위 안, 접근 끝에서 잡는 점이 캔 축에 옴.
- 변환 왕복: 데이터셋을 다시 읽어 영상 프레임이 원본 JPEG와 평균 1–1.5 그레이레벨 이내, state·action·task는 원본과 일치.
- 학습 스모크 시험: `learning/smolvla/train.sh`로 20스텝(배치 4)을 돌려 loss 1.81 → 0.92, GPU 2.1 GB, 스텝당 0.24 s, 체크포인트 저장까지 확인했습니다. 학습 대상은 VLM을 얼린 행동 전문가 1억 개 파라미터입니다. 본 학습(수만 스텝)과 Isaac 평가는 아직 하지 않았습니다.
  - `smolvla_base`는 이 LeRobot이 요구하는 전처리기 형식으로 한 번 변환해 `~/.cache/logicat/ckpt/smolvla_base_migrated`에 두었습니다(원본은 그대로, 방법은 `train.sh` 주석).
  - `smolvla_base`는 `camera1~3` 키로 사전학습돼서, 손목 영상을 `camera1`로 넣습니다(`--rename_map`). 추론 때도 같은 키로 넣어야 합니다.

## 한계와 다음 일

- **시작 자세와 관측 자세의 관절값은 시뮬 기준입니다.** 실측 관측 자세 관절값을 URDF에 넣으면 카메라가 실물보다 41° 덜 숙입니다([실험 보고서](wrist-camera-experiment-2026-12-02.md)). 시뮬은 URDF가 실물 시야에 가장 가깝게 보이는 관절값을 썼으므로, 실물의 state 값과는 차이가 납니다. 2026-12-03에 joint4 영점(−42°)을 보정해 실측 관측 자세가 (0, −0.446, −1.072, 1.985)가 됐으므로, 이 값 기준으로 시작 자세를 다시 잡고 데이터를 다시 만들어야 합니다.
- **jaw 모양:** 시뮬 화면에서 닫힌 그리퍼가 실물보다 크게(화면 아래 가운데) 보입니다. 장착 위치나 그리퍼 메시 차이로 보이며 확인하지 않았습니다.
- **세운 캔만 있습니다.** OpenMANIPULATOR-X는 손목 회전이 없어 손가락이 팔 진행 방향에 수직으로만 닫힙니다. 누운 캔은 캔 축이 팔 방향과 거의 나란할 때만 잡을 수 있어 이번에는 넣지 않았습니다.
- **수거함에 놓기는 없습니다.** 집어 드는 데까지만 시연합니다.
- 바닥은 단색 회색입니다. 무늬·얼룩·다른 물체(방해물) 랜덤화는 다음 단계입니다.
