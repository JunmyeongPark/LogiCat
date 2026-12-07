# 시뮬: 실물 그리퍼 폭 + sim/assets 물체 집기 (2026-12-03)

**결론: 실물 그리퍼 폭을 적용한 시뮬에서 팀 asset 5종을 모두 집어 들었다(25/25).** 학습 데이터용 B0의 일부다. 내려놓기(D4), 상대 위치(D9), 물체별 잡는 높이(D8)는 아직 반영하지 않았다.

![물체 5종 집기](all_objects.jpg)

## 바꾼 것 (`sim/can_teacher.py`, `sim/can_teacher_ik.py`)
- **그리퍼:** 명령값은 실물 단위(−0.010~0.019)를 그대로 쓴다. 시뮬 손가락은 캘리퍼스로 잰 실제 폭으로 움직인다(`grip_cmd_to_sim`, `docs/gripper-grasp-test/2026-12-03-jaw-width`). 기록하는 상태도 실물이 보고할 값으로 바꾼다(`grip_sim_to_cmd`).
- **물체:** `--object cola_can|coke|pokemon_bottle|chocoemon|matchaemon`(2026-12-07: 팀원이 `cola_can` asset을 지워 지금은 `coke|pokemon_bottle|chocoemon|matchaemon`). 무게는 `sim/assets/weights.txt`의 실측값(캔·종이팩 10 g, 페트 33 g)을 쓴다. USD에 적힌 값(종이팩 210 g, 페트 260 g)은 쓰지 않는다. 코크는 실행마다 6종 중 하나를 쓴다(찌그러진 것 포함).
- **잡는 높이(임시, D8 전):** 몸통 꼭대기에서 25~40 mm 아래. 페트는 어깨 아래 몸통(꼭대기 0.125 m)을 잡는다.
- **종이팩 방향:** 35 mm 면이 두 손가락 사이에 오도록 놓는다(D7: 차체가 축을 맞춘다).
- **보기용:** `--gray-floor`(회색 바닥 고정), `--overview`(3인칭 화면 저장), `sim/episode_video.py`(3인칭·손목 화면을 나란히 붙인 MP4).
- 시험: `tests/test_can_teacher_ik.py`(그리퍼 매핑 왕복, asset 파일·무게 표). 통과.

## 결과 (회색 바닥, seed 10, 물체마다 5회)
| 물체 | 성공 | 들어 올린 높이 |
|---|---|---|
| 콜라 캔 | 5/5 | 8.7~9.7 cm |
| 코크 (coke_4) | 5/5 | 9.2~12.8 cm (2회는 찌그러진 캔이 손가락 사이에서 기울어 더 올라감) |
| 페트 | 5/5 | 9.0~10.3 cm |
| 초코에몽 | 5/5 | 9.0~10.5 cm |
| 말차에몽 | 5/5 | 9.0~10.5 cm |

## 실행
```bash
python3 tools/export_urdf.py ~/.cache/logicat/planner/waffle.urdf   # 지금 URDF
~/isaacsim6_venv/bin/python sim/can_teacher.py ~/.cache/logicat/planner/waffle.urdf OUT --object chocoemon --gray-floor --overview --episodes 5
python3 sim/episode_video.py OUT
```
Isaac은 `~/isaacsim6_venv`로 실행한다. `~/IsaacLab/.venv`에서는 `from isaacsim import SimulationApp`이 실패한다.

## 남은 것
- 들고 멈추는 데서 끝난다. 내려놓기(D4)와 그리퍼 열기를 넣어야 한다.
- 상대 위치를 기록하지 않는다(D9 형식 대기).
- 시작 자세는 예전 시뮬 값(PICK_VIEW_POSE)이다. 관측 자세 `observe` 기준으로 다시 잡아야 한다.
- 누운 물체는 아직 없다(E1, E2).
- 실물 그리퍼는 전류 제한으로 쥐지만, 시뮬은 위치 제어(강성 1200)로 쥔다. 쥐는 힘은 맞추지 않았다.
