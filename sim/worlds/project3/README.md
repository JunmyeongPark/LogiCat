# 프로젝트 3 · 재활용품 분리수거 Isaac Sim 에셋

발제의 공통 맵과 경기장에 놓이는 모든 물건을 USD로 만든 묶음입니다. Isaac Sim 6.1에서 바로 열 수 있고, [waffle-mpx-lyrical](https://github.com/SpartaPA/waffle-mpx-lyrical)의 로봇을 이 맵에 올려 ROS 2로 실행할 수 있습니다.

![Isaac Sim에서 연 공통 맵](previews/isaac_overview.png)

## 들어 있는 파일

| 경로 | 내용 |
|---|---|
| `usd/project3_world.usda` | 바로 여는 장면. 물리 장면, 조명, 아래 레이아웃을 포함합니다. |
| `usd/project3_layout.usda` | 맵과 받침대·수거함·물품 배치만 담은 레이어. 로봇 장면에 참조할 때 씁니다. |
| `usd/arena/common_map.usda` | 바닥, 외벽, 내부 벽 W1~W10(고정 배치), 시작 구역 표시 |
| `usd/props/item_stand.usda` | 물품 받침대 205 × 205 × 70 mm. 변형(variant) `tagId`로 앞면 태그 21·22·23 선택 |
| `usd/props/recycle_bin.usda` | 분리수거함. 변형 `binType`(can·pet·paper)으로 색과 안쪽 뒷벽 태그 30·31·32 선택 |
| `usd/props/can_slim.usda` | 빈 슬림 캔: 지름 53 mm, 높이 134 mm, 약 11 g |
| `usd/props/pet_bottle.usda` | 빈 500 mL 페트병: 몸통 지름 65 mm, 높이 210 mm, 병목 지름 28 mm, 약 15 g |
| `usd/props/paper_pack.usda` | 빈 200 mL 종이팩: 55 × 55 × 95 mm, 약 10 g |
| `usd/props/apriltag_60mm.usda` | 태그 판 하나(변형 `tagId`로 ID 선택). 시각용 |
| `usd/props/obstacle_box.usda` | 장애물 상자 300 × 200 × 200 mm, 약 0.3 kg, 바닥에 고정하지 않은 강체 |
| `usd/rounds/` | `draw_round.py`가 만드는 회차별 물품 배치(예: `round_001`) |
| `textures/` | tag36h11 이미지 6장(ID 21·22·23·30·31·32). 인쇄에도 쓸 수 있습니다. |
| `stl/` | 3D 프린팅용 `recycle_bin.stl`, `item_stand.stl`(mm) |
| `sim/project3_scene.py` | 로봇을 이 맵에 올려 ROS 2 카메라·라이다·관절을 실행하는 스크립트 |
| `tools/` | 위 파일을 다시 만드는 스크립트와 Isaac 확인 스크립트 |
| `previews/` | Isaac 렌더 화면, 공통 맵 도면, STL 미리보기 |

## 좌표와 단위

- 단위는 m, kg이고 Z축이 위입니다(`metersPerUnit = 1`, `upAxis = Z`).
- 원점은 왼쪽 아래 외벽 기둥 중심입니다. +X는 도면 오른쪽, +Y는 도면 위쪽입니다.
- 외벽 중심선은 x = 0, 4.434 m와 y = 0, 6.334 m입니다(외곽 4464 × 6364 mm에서 기둥 30 mm를 뺀 값). 외벽에 닿는 내부 벽은 외벽 중심선에서 끝납니다.
- 벽은 두께 30 mm 상자로 모델링했습니다. 높이는 내부 벽 380 mm, 외벽 390 mm입니다.
- 받침대·수거함·물품의 원점은 모두 바닥면 가운데입니다.

| 물체 | 위치 (x, y) m | 방향 |
|---|---|---|
| 공간 1·2·3 받침대 | (0.700, 5.650)·(3.730, 5.500)·(3.750, 0.750) | 태그 면이 +X·−Y·−X |
| 캔·페트·종이 수거함 | (0.225, 2.900)·(0.225, 2.400)·(0.225, 1.900) | 앞 턱이 +X |
| 로봇 시작 | (0.55, 0.55) | +X 방향 |
| 장애물 · 우회 가능 | (2.000, 0.900) | 긴 변이 X. 아래쪽 통로, 위·아래 0.49 m·0.79 m 여유 |
| 장애물 · 우회 불가 | (2.960, 1.150) | 긴 변이 Y. 공간 3 입구를 막아 양쪽 약 0.2 m만 남음 |

## Isaac Sim에서 열기

Isaac Sim에서 **File → Open**으로 `usd/project3_world.usda`를 엽니다. Play를 누르면 물품은 강체로 움직이고, 벽·받침대·수거함은 고정 충돌체입니다.

받침대나 수거함의 태그·종류를 바꾸려면, 해당 프림을 선택한 뒤 Property 패널의 Variants에서 `tagId` 또는 `binType`을 고릅니다.

장애물은 `/World/Project3/Obstacles` 프림의 변형 `obstacle`로 놓습니다. 기본값 `none`은 장애물이 없는 전체 공정 평가 회차용이고, `bypass`는 우회 가능 위치, `blocking`은 우회 불가 위치(안전 대기 시험)입니다.

## 로봇과 함께 실행하기

`sim/project3_scene.py`는 저장소의 `sim/scene.py`와 같고, 두 가지만 다릅니다. 연습용 상자 대신 이 맵을 불러오고, 로봇을 시작 위치에 둡니다.

1. `sim/project3_scene.py`를 저장소의 `~/waffle_mpx/src/sim/`(`ros_io.py`가 있는 곳)에 복사합니다.
2. 저장소 README의 시뮬레이션 실행 방법대로 환경을 준비한 뒤 실행합니다.

```bash
~/isaacsim6_venv/bin/python src/sim/project3_scene.py simulation/waffle.urdf --output simulation --world <이 폴더>/usd/project3_layout.usda
```

`--start X Y YAW_DEG`로 시작 자세를 바꿀 수 있습니다(기본값 `0.55 0.55 0`). `--obstacle bypass` 또는 `--obstacle blocking`으로 장애물을 놓습니다(기본값 `none`). `--headless`, `--steps`, `--stereo`는 `scene.py`와 같습니다.

## 회차 추첨

```bash
python tools/draw_round.py --seed 7
```

물품 3개를 공간 1·2·3에 무작위로 나누고, 받침대 위 위치(가장자리에서 10 mm 안쪽)와 회전 방향을 정합니다. `usd/rounds/round_007.usda`(바로 열 수 있는 장면)와 `round_007.json`(실물 배치용 기록)이 생깁니다. 같은 seed는 같은 배치를 만듭니다.

## 확인한 것 (Isaac Sim 6.1, RTX 5060)

- **물리:** `project3_world.usda`를 3초 동안 실행했을 때 물품 3개는 받침대 위에서 0.5 mm(처음 띄워 둔 간격)만 내려앉고 쓰러지지 않았습니다.
- **태그:** Isaac 렌더 화면을 OpenCV(tag36h11)로 읽어 받침대 태그 21·22와 수거함 태그 30이 맞는 ID로 인식됐습니다. 태그 이미지는 AprilRobotics `tag36h11.c`의 공식 코드표로 만들었습니다.
- **로봇 장면:** `project3_scene.py`로 로봇을 시작 위치에 두고 300프레임을 오류 없이 실행했습니다. `/scan`에서 오른쪽 외벽 0.535 m(계산 0.535 m), 앞쪽 W6 2.40 m(계산 2.42 m), 왼쪽 W1 4.335 m(계산 4.335 m)를 확인했습니다.
- **장애물:** 두 위치 모두 3초 동안 0.5 mm만 내려앉고 움직이지 않았습니다. `--obstacle bypass`로 로봇을 실행했을 때 `/scan`이 14.8° 방향에서 장애물을 1.348 m(계산 1.369 m)로 잡았습니다.
- **확인하지 않은 것:** 실제 집기·놓기, Nav2 주행, 실물과의 마찰·질량 차이입니다.

## 실물과 다를 수 있는 점

- 물품 질량과 마찰 계수는 근사값입니다. 실제 물품을 재면 각 `props/*.usda`의 `physics:mass`를 고칩니다.
- 페트병 충돌은 볼록 분해(convexDecomposition)로 계산해, 병목 근처 형상이 실제와 조금 다릅니다.
- 실물 벽은 벽판(380·720 mm)과 기둥을 조합해 세우므로 길이가 도면과 몇십 mm 다를 수 있습니다. 설치 후 공지하는 실측 좌표가 우선합니다.

## 다시 만들기

```bash
pip install usd-core numpy pillow manifold3d
python tools/make_tags.py      # textures/
python tools/build_usd.py      # usd/
python tools/make_stl.py       # stl/
~/isaacsim6_venv/bin/python tools/check_in_isaac.py --headless   # previews/isaac_*.png, 물리·태그 확인
```
