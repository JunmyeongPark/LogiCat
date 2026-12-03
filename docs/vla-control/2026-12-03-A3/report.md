# A3 shadow 실행기 (2026-12-03)

**결론: 실행기와 검사는 동작한다. smolvla_base 출력은 로봇에 보내면 안 되는 값이라는 것을 검사가 잡아냈다.** 학습 전 모델이라 예상한 결과다. 정책 자체 판정은 B2 체크포인트가 나온 뒤 같은 명령으로 다시 한다. 팔에는 아무것도 보내지 않았다.

## 무엇을 하나
`learning/smolvla/live_ros.py --shadow LOG.jsonl`는 추론마다 50스텝 chunk를 다음 세 가지로 검사한다.
- **관절 한계와 NaN:** 한계는 driver와 같은 URDF(`~/.cache/logicat/planner/waffle.urdf`)에서 읽는다.
- **cuMotion 구 모델 충돌:** 자기 충돌, 바닥 충돌, 팔과 바닥 사이 최소 거리를 본다(`isaac_ros/cumotion_check`).
- **발행과 기록:** chunk를 `/learning/predicted_action`(JointTrajectory, 컨트롤러가 받지 않는 토픽)으로 발행하고, 추론마다 JSON 한 줄을 남긴다.

시험: `tests/test_live_ros_state.py`(한계·NaN 판정, URDF 한계 읽기). 통과.

## 실물 결과 (관측 자세, smolvla_base, `pick up the can`, 50회 연속)
| 항목 | 결과 |
|---|---|
| 추론 지연 | 중앙값 142 ms, p95 147 ms (충돌 검사 포함, 첫 회 제외) |
| NaN | 0건 |
| 관절 한계 밖 | 2500스텝 중 96.0% (gripper 2395, joint1 140, joint3 3, joint4 2) |
| 자기 충돌 | 79.5% |
| 바닥 충돌 | 0%, 팔과 바닥 사이 최소 0.023 m |
| 출력 범위 | joint1 −1.05~2.33, gripper −0.745~1.264 (한계 −0.010~0.019 m) |

gripper가 거의 모든 스텝에서 한계 밖인 것은 smolvla_base가 다른 로봇의 6차원 행동으로 학습돼 우리 gripper 단위(m)를 모르기 때문으로 본다(확인 안 함).

## 다음
- B2 체크포인트가 나오면 같은 명령으로 다시 돌려 판정한다. 기준(제안): NaN 0, 한계 밖 0, 충돌 0.
- C3 실행에서는 이 검사를 통과한 chunk만 보내도록 쓴다(D1 실행 방식과 함께 정함).
