# docs

LogiCat 설계 문서, 시험 기록, 작업 기록을 모아 둔 폴더다.

## 작성 규칙

- 파일이나 폴더마다 한 줄씩 적는다. 줄 형식: `| 이름 | 작성자 | 설명 |`.
- **자기가 올린 줄만 채우거나 고친다.** 설명이 빈 줄은 작성자가 채운다.
- 설명은 한두 문장으로 쓴다. 무엇인지, 결론이 있으면 결론을, 자세한 내용은 어디에 있는지 적는다.
- 새 파일을 올리면 같은 커밋에서 이 표에 줄을 추가한다. 작성자는 그 파일을 처음 올린 사람이다.

## 목록

| 이름 | 작성자 | 설명 |
|---|---|---|
| [`apriltag-verify/`](apriltag-verify/) | pizzaafterhangover | 함 AprilTag 인식 실물 검증(2026-12-09). 카메라 기준 위치는 정확하고 수평 오차는 1.5 cm 이내다. 높이는 실제 카메라가 URDF보다 약 7° 더 숙여져 있어 +5~18 cm 틀린다. 인식 거리는 `bin_look_pose` 0.36~0.91 m, 손목 올림 0.82~1.65 m(2배 확대하면 2.27 m). 프레임 90장 데이터 포함 |
| [`can-dataset-isaac.md`](can-dataset-isaac.md) | Jourmain |  |
| [`cor/`](cor/) | Jourmain |  |
| [`coverage-invalidation-design.md`](coverage-invalidation-design.md) | WindForce08 |  |
| [`figures/`](figures/) | Jourmain |  |
| [`gripper-grasp-test/`](gripper-grasp-test/) | pizzaafterhangover | 물품별 그리퍼 Goal Current 시험(2026-12-03). 종이팩 60 raw, 페트·캔 90 raw. 실효 최대는 90 raw. 리포트, 원본 데이터, 적용 가이드 |
| [`html/`](html/) | WindForce08 |  |
| [`img/`](img/) | Jourmain |  |
| [`install.md`](install.md) | Jourmain |  |
| [`mission-bin-first-plan.md`](mission-bin-first-plan.md) | WindForce08 |  |
| [`mission-flow.md`](mission-flow.md) | Jourmain |  |
| [`nav2-drive-modes.md`](nav2-drive-modes.md) | WindForce08 |  |
| [`packages.md`](packages.md) | Jourmain |  |
| [`pr/`](pr/) | WindForce08 |  |
| [`progress-log.md`](progress-log.md) | Jourmain |  |
| [`real-robot-bringup.md`](real-robot-bringup.md) | WindForce08 |  |
| [`real-robot-test-guide-2026-12-08.md`](real-robot-test-guide-2026-12-08.md) | WindForce08 |  |
| [`real-robot-test-guide.md`](real-robot-test-guide.md) | WindForce08 |  |
| [`sm-scenario-random.md`](sm-scenario-random.md) | WindForce08 |  |
| [`smolvla-branch-analysis.md`](smolvla-branch-analysis.md) | Jourmain |  |
| [`smolvla-branch-instructions.md`](smolvla-branch-instructions.md) | Jourmain |  |
| [`smolvla-implementation-plan.md`](smolvla-implementation-plan.md) | Jourmain |  |
| [`smolvla-instructions.md`](smolvla-instructions.md) | Jourmain |  |
| [`smolvla-selection.md`](smolvla-selection.md) | Jourmain |  |
| [`smolvla-weight-check-plan.md`](smolvla-weight-check-plan.md) | Jourmain |  |
| [`state-machine-and-narration.md`](state-machine-and-narration.md) | Jourmain |  |
| [`state-machine-design.md`](state-machine-design.md) | WindForce08 |  |
| [`teleop-data-acquisition.md`](teleop-data-acquisition.md) | Jourmain |  |
| [`teleop-masked-vla-plan.md`](teleop-masked-vla-plan.md) | Jourmain |  |
| [`vla-approach-experiment-2026-12-07.md`](vla-approach-experiment-2026-12-07.md) | Jourmain |  |
| [`vla-architecture-comparison.md`](vla-architecture-comparison.md) | Jourmain |  |
| [`vla-grid-collection-plan.md`](vla-grid-collection-plan.md) | Jourmain |  |
| [`vla-options-comparison.md`](vla-options-comparison.md) | Jourmain |  |
| [`work-record-2026-12-04.md`](work-record-2026-12-04.md) | WindForce08 |  |
| [`wrist-camera-experiment-2026-12-02.md`](wrist-camera-experiment-2026-12-02.md) | Jourmain |  |
| [`상태기계구조`](상태기계구조) | WindForce08 |  |
