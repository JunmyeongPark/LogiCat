# A2 실물 상태·영상 입력 (2026-12-03)

**결론: 관절값·영상 입력 통과.** 물체 상대 위치 입력은 팀 논의 뒤로 미뤘다([논의 자료](../2026-12-03-A2-discussion.md)). 로봇에는 아무것도 보내지 않았다.

## 무엇을 만들었나
- `learning/smolvla/live_ros.py`: `/joint_states`와 `/camera/color/image_raw/compressed`(BEST_EFFORT)를 받아 SmolVLA 입력을 만들고 한 chunk를 추론한다.
- `observation.state` = joint1–4 (rad), gripper_left_joint (m). **이름으로 골라 넣는다.** 드라이버는 gripper를 맨 앞, 바퀴를 맨 뒤에 내보내서 순서대로 넣으면 값이 섞인다.
- 시험: `tests/test_live_ros_state.py` (드라이버 순서 → 데이터셋 순서, 관절 누락 시 오류). 통과.

## 실물 결과 (관측 자세, 20회, 0.5 s 간격)
| 항목 | 결과 | 기준 |
|---|---|---|
| state | (−0.0031, −0.4449, −1.0661, 1.9865, −0.0090) | 끝난 직후 `ros2 topic echo /joint_states`: (−0.0031, −0.4433, −1.0661, 1.9865, −0.0090), 차이는 joint2 엔코더 한 틱(0.0016 rad) 떨림 |
| 영상 수신률 | 15–26 fps (첫 회 6 fps는 시작 직후) | 10 fps 이상 |
| 메시지 나이 | 관절 0–105 ms, 영상 12–112 ms | |
| 추론 지연 | 중앙값 158 ms, p95 167 ms (첫 회 586 ms 제외) | (A3에서 기준) |

## 한계
- **체크포인트는 설계대로 `smolvla_base` 하나다.** 언어 경로(A3, 가중치 공유형)와 행동 경로가 VLM 앞 16층을 같은 체크포인트에서 쓴다([분기 분석](../../smolvla-branch-analysis.md)). 캔 파인튜닝은 VLM을 얼리고 행동 전문가만 학습해 공유가 유지되지만, 아직 20스텝 스모크 시험만 했다(`can-dataset-isaac.md`). 그래서 지금 출력 동작은 우리 로봇용으로 학습되지 않은 값이다. 입력 형식 확인만 했다. 학습한 체크포인트는 손목 영상을 `observation.images.camera1` 키로 받아야 한다(`train.sh --rename_map`).
- 팔이 멈춘 상태에서만 확인했다. 움직이는 동안의 관절-영상 시간차는 C 단계에서 본다.
