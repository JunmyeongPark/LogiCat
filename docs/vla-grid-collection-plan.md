# 격자 위치 수집 계획 (데이터 다양성, LogiCat + AUTOBOT)

작성 2026-12-07. 실험 기록 `docs/vla-approach-experiment-2026-12-07.md`의 분석(시연 물체 위치가 가운데·좌·우 세 자리에 몰려 있음)에 따라, 물체를 5×5 가상 격자 위 여러 자리에 놓고 다시 모은다.

## 1. 무엇을 모으나

- 5×5 격자 25칸 중 **1, 2, 4, 5, 6, 10번은 뺀다** → **19칸**.
- 칸마다 **4회**.
- **16가지 Case** × 19칸 × 4회 = **1,216 에피소드** (Case당 76).
- Case 1~8은 **LogiCat**, 9~16은 **AUTOBOT**이 찍고 데이터를 합친다 (팀당 608).

| Case | 담당 | 클래스 | 물체 | 자세 | 지시문 | 폴더 이름 |
|---|---|---|---|---|---|---|
| 1 | LogiCat | 캔 | 캔 | 누움 | approach the can | `grid_can_lying_NN` |
| 2 | LogiCat | 캔 | 캔 | 서 있음 | approach the can | `grid_can_standing_NN` |
| 3 | LogiCat | 캔 | 찌그러진 캔 | 누움 | approach the can | `grid_can_crushed_lying_NN` |
| 4 | LogiCat | 캔 | 찌그러진 캔 | 서 있음 | approach the can | `grid_can_crushed_standing_NN` |
| 5 | LogiCat | 페트 | 라벨 있음 | 누움 | approach the bottle | `grid_pet_label_lying_NN` |
| 6 | LogiCat | 페트 | 라벨 있음 | 서 있음 | approach the bottle | `grid_pet_label_standing_NN` |
| 7 | LogiCat | 페트 | 라벨 없음 | 누움 | approach the bottle | `grid_pet_nolabel_lying_NN` |
| 8 | LogiCat | 페트 | 라벨 없음 | 서 있음 | approach the bottle | `grid_pet_nolabel_standing_NN` |
| 9 | AUTOBOT | 종이팩 | 초코 | 누움 | approach the carton | `grid_carton_choco_lying_NN` |
| 10 | AUTOBOT | 종이팩 | 초코 | 서 있음 | approach the carton | `grid_carton_choco_standing_NN` |
| 11 | AUTOBOT | 종이팩 | 찌그러진 초코 | 누움 | approach the carton | `grid_carton_choco_crushed_lying_NN` |
| 12 | AUTOBOT | 종이팩 | 찌그러진 초코 | 서 있음 | approach the carton | `grid_carton_choco_crushed_standing_NN` |
| 13 | AUTOBOT | 종이팩 | 말차 | 누움 | approach the carton | `grid_carton_matcha_lying_NN` |
| 14 | AUTOBOT | 종이팩 | 말차 | 서 있음 | approach the carton | `grid_carton_matcha_standing_NN` |
| 15 | AUTOBOT | 종이팩 | 찌그러진 말차 | 누움 | approach the carton | `grid_carton_matcha_crushed_lying_NN` |
| 16 | AUTOBOT | 종이팩 | 찌그러진 말차 | 서 있음 | approach the carton | `grid_carton_matcha_crushed_standing_NN` |

`NN` = 격자 번호 두 자리(03, 07, …, 25). 폴더 하나 = Case 하나 × 칸 하나, 4개씩. 저장 위치 `~/vla_dataset/grid/<폴더>/episodes/`.

## 2. 격자

### 기준 거리 (기존 데이터에서 잰 값)

기존 `*_nearfar` 녹화 42개의 마지막 자세(=손가락이 물체를 감싼 자세)를 순기구학으로 바꿔 물체 중심 위치를 구했다.

- 순기구학: 시뮬 1000개로 맞춘 팔 기하(관절2 높이 177.4 mm, TCP 125.9 mm, 잔차 0.2 mm). 실측 엔코더 값에 처짐 보정(`0.0548·τ2`, `0.0513·τ3`)을 더해 계산. 시뮬에서 손끝 위치와 물체 중심의 수평 차이는 2 mm 이내.
- 거리는 **팔 joint1 회전축(팔 받침 회전 중심)에서 앞쪽으로** 잰 값.

| | 기존 녹화에서 | 격자에 쓸 값 |
|---|---|---|
| **멀리 (far)** | 34.9 ± 1.4 cm (21개, 클래스별 32.7~36.3) | **35.0 cm → 3번 칸** |
| **가까이 (near)** | 21.5 ± 1.7 cm (21개, 클래스별 19.3~23.1) | **21.5 cm → 23번 칸** |
| 좌·우 (참고) | 기존 left/right 옆 거리 ±10~16 cm | 가로 끝 칸 ±12 cm |

### 칸 간격

- **세로(앞뒤) 3.4 cm**: (35.0 − 21.5) / 4 = 3.375 cm.
- **가로(좌우) 6.0 cm**: 기존 좌·우 녹화 범위(±12 cm 안팎)를 덮도록. 세로와 같은 3.4 cm로 하면 좌우가 ±6.8 cm밖에 안 돼 기존 좌·우 위치보다 좁아진다.

### 번호와 좌표

로봇 뒤에서 앞을 보는 방향 기준. 1번 줄이 가장 멀고, 각 줄은 왼쪽에서 오른쪽으로 번호를 매긴다. 좌표는 (joint1 축에서 앞쪽 cm, 왼쪽 + cm).

```text
              왼쪽 +12    +6       0       −6     오른쪽 −12
앞 35.0 cm      ×1       ×2      [3]      ×4       ×5       ← far
앞 31.6 cm      ×6       [7]     [8]      [9]      ×10
앞 28.3 cm     [11]     [12]     [13]     [14]     [15]
앞 24.9 cm     [16]     [17]     [18]     [19]     [20]
앞 21.5 cm     [21]     [22]     [23]     [24]     [25]      ← near
                               (로봇)
```

`×` = 빼는 칸, `[n]` = 찍는 칸 (19칸).

| 칸 | 앞 (cm) | 옆 (cm) | 칸 | 앞 | 옆 | 칸 | 앞 | 옆 |
|---|---|---|---|---|---|---|---|---|
| 3 | 35.0 | 0 | 13 | 28.3 | 0 | 20 | 24.9 | −12 |
| 7 | 31.6 | +6 | 14 | 28.3 | −6 | 21 | 21.5 | +12 |
| 8 | 31.6 | 0 | 15 | 28.3 | −12 | 22 | 21.5 | +6 |
| 9 | 31.6 | −6 | 16 | 24.9 | +12 | 23 | 21.5 | 0 |
| 11 | 28.3 | +12 | 17 | 24.9 | +6 | 24 | 21.5 | −6 |
| 12 | 28.3 | +6 | 18 | 24.9 | 0 | 25 | 21.5 | −12 |
| | | | 19 | 24.9 | −6 | | | |

- 바닥에 칸 중심을 표시(테이프·점)하고 **물체 중심을 그 점 위에** 놓는다.
- 주의: 기존 **누운 물체는 앞 22~28 cm에서만** 찍었다. 누움으로 3·7·8·9번(앞 31.6~35 cm)에 닿는지 Case 시작 전에 한 번 확인하고, 안 닿으면 그 칸은 비워 두고 기록한다.

## 3. 실험 조건 (기존 수집 설정 그대로)

두 팀이 같은 조건으로 찍어야 합칠 수 있다.

| 항목 | 값 |
|---|---|
| 방식 | 리더→팔로워 원격조종, 변화량 추종. 팔로워 쪽에서 녹화 |
| 녹화 | 10 fps, 관절 1~4 (엔코더 rad, 처짐 보정 없음), 그리퍼 제외 |
| 카메라 | 손목 RealSense D435 컬러 640×480 30 fps, 자동 노출 유지, MJPEG q90 스트림 → 저장 JPEG |
| 시작 자세 | `x` 키: (0, −0.446, −1.072, 1.985) rad |
| 그리퍼 | 녹화 전 손으로 열어 둠, 녹화 중 동기화 안 함 |
| 접근 | 물체 **위쪽**을 감싸 닫기 직전 자세까지, **천천히 7~8초** (한 frame 관절 이동 0.08 rad 이하 권장, 마지막 구간 특히 천천히) |
| 끝 | 도착 후 잠깐 멈추고 `s`. 저장 시 시작 정지 1 frame, 끝 정지 5 frame(0.5초)만 남기고 자동 자름 |
| 판정 | 성공 `s` / 실패 `f` / 버림 `d` (흔들림·STALE·블러 심하면 `d`) |
| 지시문 | 클래스별: `approach the can` / `approach the bottle` / `approach the carton` |
| 물체 방향 | 서 있음: 앞면(라벨·그림)이 카메라를 향함. 누움: 긴 축이 로봇 쪽(반지름 방향), 끝 방향은 기존 녹화와 같게 (`docs/figures/grid-placement-reference.jpg`) |
| 조명·배경 | 기존과 같은 실내 조명, 같은 바닥. 방해물 없음 |
| 저장 형식 | `episodes/ep_NNNNN/{rgb/*.jpg, data.npz, meta.json}` (logicat-teleop `EpisodeWriter`) |

기존 녹화의 시작 화면 (위: 누운 캔·페트·종이팩, 아래: 서 있는 종이팩, 가까운 캔, 먼 캔):

![배치 참고](figures/grid-placement-reference.jpg)

## 4. 녹화 명령 (LogiCat 노트북)

`~/vla_dataset/manifest.csv`에 `grid` 행 304개(16 Case × 19칸)를 넣었다.

```bash
sh ~/vla_dataset/record.sh grid_can_lying_03
```

```bash
sh ~/vla_dataset/status.sh grid
```

권장 순서: Case 하나를 정해 칸 3 → 7 → 8 → … → 25 순서로 칸마다 4개. 진행은 구글 시트 두 번째 표(`격자 수집` 탭)에 칸별 개수로 적는다.

AUTOBOT은 같은 폴더 이름(`grid_<Case>_NN`)과 같은 저장 형식으로 찍어 폴더째 넘기면 그대로 합칠 수 있다.
