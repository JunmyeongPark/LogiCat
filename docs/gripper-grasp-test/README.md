# 그리퍼 파지 강도 시험

물품별로 그리퍼 Goal Current를 약한 값부터 올려 가며, 찌그러지지 않고 빠지지 않게 잡히는 값을 찾는다.

## 결론 (2026-12-03, 연습 회차)

| 물품 | 쓸 값 | 근거 |
|---|---|---|
| 종이팩 (세움·눕힘) | **60 raw (0.161 A)** | 30·60 안정, 90에서 둘 다 찌그러짐. 눕힘 60은 경계("살짝 찌그러지려는 듯") |
| 페트 | **90 raw (0.242 A)** | 30 미끄러짐, 60부터 안정. 물을 채우고 뚜껑을 닫아 쓰므로 최대값 |
| 캔 | **90 raw (0.242 A)** | 시험 범위 전체에서 안정 |

- **실효 최대는 90 raw.** 120~300 raw로 설정해도 정상 전류가 0.242 A(90 raw)에서 멈췄다. OpenCR 펌웨어는 값을 제한하지 않으므로 모터 레지스터(Current Limit 38 또는 PWM Limit 36) 상한으로 추정한다. 원인은 조사하지 않기로 했다. 90 raw보다 큰 값은 쓰지 않는다.
- 시험한 페트가 물이 찬 상태였는지는 기록되지 않았다. 재시험은 하지 않기로 했다(2026-12-03 결정).
- 판정은 사람이 닫힌 그리퍼에서 물체를 손으로 당기거나 흔들어 본 결과다(o 안정 / s 미끄러짐·이탈 / c 찌그러짐).
- 자세한 수치와 그래프: [2026-12-03/report.md](2026-12-03/report.md)
- 처음 보는 사람을 위한 설명(왜·무엇을·내 로봇에 적용하는 법·재질별 적용): [goal-current-guide.md](goal-current-guide.md)

## 조건

- 그리퍼 XM430-W350 (ID 15), Operating Mode 5 (Current-based Position). 1 raw = 2.69 mA.
- Goal Current는 하드웨어 플러그인 파라미터로 바꾼다: 시작 시 `LOGICAT_GRIPPER_GOAL_CURRENT=<raw>`, 실행 중 `ros2 param set /turtlebot3manipulationsystem gripper_goal_current <raw>` (0~300 허용).
- 2026-12-03 시험은 이 로봇에서 잰 그리퍼 tick(열림 1586, 닫힘 범위 1637)을 0.019(열림)~−0.010(닫힘)에 직선으로 대응시킨 시험용 드라이버로 했다. 이 대응은 main에 넣지 않았다. main의 `gripper_left_joint`는 범위 −0.003~0.0225 m(열림 0.0215)라서 **원본 데이터의 위치 값은 main 단위가 아니다.** 전류 값과 결론(쓸 값)은 위치 단위와 관계없다.

## 다시 하기

Pi (bringup이 꺼진 상태, 로봇 연결):

```bash
source ~/LogiCat_ws/install/setup.bash
python3 ~/LogiCat_ws/src/LogiCat/tools/gripper_sweep.py --objects carton_up carton_side pet can --kind practice
```

PC (결과 폴더를 가져와서):

```bash
rsync -a pi:grip_runs/<회차> ~/grip_runs/
python3 tools/gripper_report.py ~/grip_runs/<회차>                         # 한 회차
python3 tools/gripper_report.py RUN1 RUN2 --out docs/gripper-grasp-test/<날짜>  # 여러 회차 합본
```

`<날짜>/data/` 아래 원본(`meta.json`, `trials.csv`, `ts/`)으로 같은 리포트를 다시 만들 수 있다.
