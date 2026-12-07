# 팀원 원격조종 경로로 통합 (2026-12-07)

**결론: 시연 데이터는 팀원의 리더-팔로워 원격조종(`learning/teleop/leader_follower.py`)으로 실물에서 직접 모은다.** `origin/teleop/leader-follower`를 `control/vla`에 합쳤고, 아래 결정에 맞춰 우리 로봇 기준으로 바꿨다. 실물 시험은 아직 하지 않았다.

## 결정 (사용자, 2026-12-07)

| 항목 | 결정 |
|---|---|
| 기본 로봇 | **`mine`(이 로봇, 공식 조립)**. bringup `robot:=`, 원격조종·보정 도구 `--robot`의 기본값. 팀원 로봇은 `robot:=team`을 준다 |
| 바퀴 | 이 로봇 설정 유지: `wheels_reversed`는 `team`에서만 켠다 |
| 모터 버스 | **Waffle 3 Mbps 기준**(`logicat_waffle3` 펌웨어, 모든 모터 Baud Rate 5). usb_to_dxl 경로의 기본 속도도 3 Mbps(`--baud`로 변경) |
| VLA 범위 | **팔 뻗기(관절 1~4)만**. 그리퍼는 VLA에서 빼고, 열기·닫기·잡기 판정은 팀원 방식대로 따로 한다 |
| 데이터 | **실물 원격조종 위주**. 시뮬 캔 데이터와 B0 시뮬 시연은 보류(파일은 둔다) |
| 카메라 | 손목 D435만. 외부 카메라는 없다 |
| 녹화 | 팔로워 팔 관절 1~4의 **Present Current [A]를 에피소드 `data.npz`의 `current`**(N×4)로 남긴다. 정책 입력이 아니며 `to_lerobot.py`는 읽지 않는다 |

## 바꾼 것

- **합치기 충돌 6개:** 로봇별 영점·관절 한계·준비/휴식 자세·모터 속도는 팀원 쪽(`robot:=team|mine`)을 따르고, 그리퍼 Goal Current·열림/닫힘 tick·팔 전류 effort는 우리 쪽을 남겼다. 예전 환경 변수 `LOGICAT_JOINT1/4_OFFSET`와 우리 `home_pose`는 없어졌다(팀원 `arm_ready_positions`가 같은 자세 (0, −1, 0.7, 0.3)로 대신한다).
- **`mine` 관절 한계:** joint3 하한을 −1.08로(관측 자세 −1.072, 이 로봇에서 실물 도달). URDF·드라이버·원격조종 스크립트가 같은 값이다.
- **그리퍼 tick 1586/3223:** 이 로봇에서 잰 값이라 `mine`에서만 쓴다. `team`은 기존 선형 환산을 쓴다.
- **3 Mbps:** `leader_follower.py`, `tools/arm_torque.py`, `tools/arm_pair.py`에 `--baud`(기본 3,000,000).
- **전류 기록:** `OpenCR.present_current()`(제어 테이블 264–273), `DxlMotors.present_current()`(모터 주소 126).
- 팀원이 지운 `sim/assets/cola_can`을 시뮬 물체 목록에서 뺐다.

## 확인

- `tests/` 60개 통과(GPU 메모리가 필요한 `test_branch_equivalence.py`는 이번 변경과 무관해서 제외).
- 드라이버 xacro를 `robot:=mine`과 `robot:=team`으로 펼쳐 영점·바퀴·그리퍼 tick·관절 한계가 의도대로인지 확인. `turtlebot3_manipulation_hardware` PC 빌드 통과.
- 펌웨어 계산 시험(`firmware/teleop_control/test_control.cpp`) 통과.

## 남은 것 (실물, 사용자가 시킬 때)

1. 이 로봇 OpenCR에 `logicat_waffle3` 펌웨어가 올라가 있는지 확인(시험 펌웨어면 교체).
2. 팀원 원격조종을 3 Mbps 보드에서 처음 돌려 본다: 리더 연결, `x` 시작 자세, `z` 추종, 녹화 1건, `current`가 유한한지.
3. 리더 팔이 토크 OFF로 처지면 중력 보상을 검토한다. 그때 `firmware/`의 전류 제어 코드를 다시 쓴다.

## 그만 키우는 것

`tools/teleop_dataset/`(우리 텔레옵 패키지), `learning/smolvla/bag_to_episode.py`·`record_teleop.py`·`teleop_relay.py`·`opencr_joint_states.py`, `firmware/`(1 kHz 전류 제어). 지우지 않고 기록으로 둔다.

## 팀원 문서와 지금 코드가 다른 점

팀원이 쓴 문서는 고치지 않았다. 아래는 `control/vla` 코드 기준 차이다.

- `README.md`: bringup 예시가 "기본 `robot:=team`"이라고 적혀 있지만 `control/vla`의 기본값은 `robot:=mine`이다. `mine`의 joint3 하한은 −1.08이고, `wheels_reversed`는 `team`에서만, 그리퍼 tick 1586/3223은 `mine`에서만 쓴다.
- `docs/teleop-masked-vla-plan.md`: 에피소드가 `state(N,5)`, `action(N,5)`, `rgb_raw/`로 적혀 있지만 코드는 `state(N,4)`, `action(N,4)`, `timestamp`, `current(N,4)`를 저장하고 `rgb/`(원본 손목 영상)만 쓴다. `--robot` 기본값 `mine`, `--baud` 기본 3 Mbps.
- `learning/teleop/leader_follower.py` 맨 위 설명에는 녹화 항목에 `current`가 빠져 있다.
