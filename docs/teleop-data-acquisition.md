# 원격조종 시연 데이터 취득 구조

접근 VLA(관절 1~4) 학습용 실물 시연을 모으는 전체 구조. LogiCat·AUTOBOT 두 팀이 같은 방식으로 찍어 합칠 수 있게 정리했다. 2026-12-07 기준.

## 1. 한눈에

```text
 리더 팔 (pa10)                     노트북 (팔로워 PC)                         팔로워 팔 (pa01)
 사람이 손으로 움직임                                                          손목 D435
 OpenCR ── USB ── Pi(pa10)                                                     OpenCR ── USB ── 노트북
   │  관절 읽기 50 Hz                                                            │
   └─ UDP 5555 ─────────────►  armdash (leader_follower.py follower)  ── 목표 ──►│ 모터 11~15
      seq, 시각, 관절1~4, 그리퍼    │  목표 = 시작값 + (리더 − 리더 시작값)           │
   ◄─ UDP 5556 ─────────────────┘  x/b 때 리더 이동 명령(GOTO/FREE/HOLD)            │
                                    │                                              │
                                    │◄── HTTP MJPEG (q90) ── Pi(pa01) wrist_cam_mjpeg.py ◄── ROS image_raw (640x480, 30 fps)
                                    ▼
                         10 Hz 녹화: 사진(JPEG q95) + 팔로워 관절 + 목표
                         ~/vla_dataset/<split>/<폴더>/episodes/ep_NNNNN/
```

- 사람은 **리더**를 잡고 움직이고, **팔로워**가 변화량을 따라 한다. 녹화는 팔로워 쪽(관절 + 손목 카메라)만 한다.
- VLA는 **접근만** 한다. 그리퍼는 녹화하지 않고 동기화하지 않는다(그리퍼는 녹화 전 손으로 열어 둠).

## 2. 장비와 역할

| 역할 | 기기 | 주소 | 펌웨어 / 설정 |
|---|---|---|---|
| 팔로워 PC | 노트북 | 10.2.150.67 | 팔로워 OpenCR이 USB(`/dev/ttyACM*`)로 연결 |
| 팔로워 팔 | pa01 팔 | | OpenCR = **usb_to_dxl** 중계, 모터 11~15 직접 제어, `--robot team` |
| 카메라 | pa01 Pi | 10.2.150.66 | 손목 RealSense D435, MJPEG `http://10.2.150.66:8080/stream` |
| 리더 팔 | pa10 Pi | 10.2.150.64 | OpenCR = usb_to_dxl(TurtleBot3 펌웨어도 자동 인식), `--robot team` |

- 공유기가 IP를 자주 바꾼다. `.local`이 안 풀리면 mDNS 직접 질의(HANDOFF 9절).
- Wi-Fi 절전이 켜져 있으면(특히 pa10) 왕복 1초까지 늘어 리더가 `STALE`이 된다. `sudo iw dev wlan0 set power_save off`.
- 팔 모터는 **12 V 전원**이 켜져 있어야 응답한다(USB만으로는 OpenCR만 켜짐).

## 3. 모터 설정 통일 (로봇마다 한 번)

모든 팔이 **같은 실제 자세에서 같은 관절값**을 읽도록 모터 설정을 맞춘다. 그래야 두 팔 차이 보정(calibrate) 없이 쓸 수 있고, 팀 간 데이터가 같은 기준이 된다.

| 항목 | 값 |
|---|---|
| 모터 | XM430-W350 팔 ID 11~14, 그리퍼 ID 15 (바퀴 XM430-W210 ID 1·2) |
| 통신 | Protocol 2.0, **1 Mbps** (Baud Rate 값 3). 바퀴·그리퍼 포함 전부 |
| 운전 모드 | 관절 11~14: Position(3) 또는 Extended Position(4) / 그리퍼 15: **Current-based Position(5)** |
| 영점 (Homing Offset, 주소 20) | 기준 팔(pa01)의 초기 자세 각도에 맞춤: ID 11~15 = **270°, 61°, 266°, 173.3°, 109.7°** |

순서 (노트북에서):

1. OpenCR에 usb_to_dxl 굽기: `usb2dxl` (`~/.bashrc` 함수, 포트 자동). 바이너리 `~/.local/share/logicat/usb_to_dxl.bin`, 소스 `~/craft/firmware/usb_to_dxl`.
2. 팔 12 V 켜고, 손으로 기준 초기 자세를 잡음(토크 꺼진 상태).
3. 통신 속도가 1 Mbps가 아니면(예: 3 Mbps) 주소 8에 3을 써서 바꿈.
4. `armhome` (확인) → `armhome --write` (쓰기). = `tools/arm_homing.py`. 새 영점 = 기존 + (목표 − 현재). 기록 `~/.config/logicat/homing_log.jsonl`.

주의:
- Position(3)·Current-based Position(5) 모드는 영점을 **±1024(90°)**까지만 옮긴다. 넘으면 모터가 무시하므로 도구가 ±1024로 자르고 경고한다(정확히 맞추려면 Extended Position(4)).
- 관절1은 기준 팔이 모터를 90° 돌려 단 조립이라 대개 +90°(~1024) 차이가 난다. 손목(관절4)은 약 −43°.
- 영점을 바꾼 팔은 모두 **`--robot team`** 설정으로 돌린다(관절1 +90°, 관절4 −0.733 rad 보정). `mine`으로 돌리면 시작 자세로 갈 때 관절1이 90° 돌아간다.
- DYNAMIXEL Wizard(`wizard`)는 포트를 잡으므로 도구를 쓸 때는 **연결끊기**.

두 팔 차이: 두 팔 모두 영점을 맞췄으면 `armpair zero --leader-robot team`(차이 0 저장, `~/.config/logicat/arm_pair.json`). 맞추지 않은 팔이 섞이면 같은 자세에 두고 `armpair calibrate`.

## 4. 원격조종

리더 (pa10에서):

```bash
cd ~/waffle_mpx/src && python3 learning/teleop/leader_follower.py leader --follower 10.2.150.67 --robot team
```

- 리더는 토크를 끈 채 관절 1~4 + 그리퍼를 **50 Hz**로 읽어 UDP 5555로 보낸다(seq, 리더 시각, 관절).
- 팔로워가 UDP 5556으로 보내는 명령: `GOTO`(토크 켜고 천천히 이동), `FREE`(토크 끔), `HOLD`(그 자리 유지).

팔로워 (노트북): `sh ~/vla_dataset/record.sh <폴더>` → `armdash --out ~/vla_dataset/<split>/<폴더> --task "<지시문>"` (`--robot team --leader-robot team --no-limits`).

| 키 | 동작 |
|---|---|
| `x` | 팔로워 → 시작 자세 (0, −0.446, −1.072, 1.985) rad 절대 이동. 리더 → 시작 자세 − 저장된 차이. 리더는 토크로 잡힘 |
| `z` | 리더 토크 해제, 따라가기 시작. 팔로워 목표 = z 때 팔로워 목표 + (리더 − z 때 리더) |
| `r` / `s` / `f` / `d` | 녹화 시작 / 성공 저장 / 실패 저장 / 버림 |
| `b` / `h` / `q` | 휴식 자세 / 따라가기 멈춤 / 종료(팔로워 토크 유지) |

- 변화량 추종이라 두 팔 영점이 1~2° 달라도 동작에는 거의 영향이 없다.
- `x`·`z`는 팔로워 **목표값** 기준(실측 아님): 관절2 처짐이 매번 리더에 누적되지 않게.
- 팔로워 프로필: 가속 20, 속도 150. 시작 자세 이동은 느린 프로필(10, 40).

## 5. 카메라 경로

| 단계 | 내용 |
|---|---|
| 센서 | D435 컬러 640×480, 30 fps, **자동 노출 유지** (`rs_launch.py rgb_camera.color_profile:=640,480,30 enable_depth:=false`) |
| ROS 토픽 | `/camera/camera/color/image_raw` (**raw**, 압축 토픽 안 씀) |
| 전송 | pa01 `wrist_cam_mjpeg.py --quality 90 --no-crosshair`: raw를 받아 **JPEG q90**으로 인코딩, HTTP MJPEG (Wi-Fi로 raw 900 KB/frame은 못 보냄) |
| 노트북 | MJPEG를 받아 디코딩, 마지막으로 도착한 frame을 관절과 짝지음 |
| 저장 | **JPEG q95**, 10 fps |

즉 원본은 raw 토픽이지만 저장 사진은 q90 압축 → q95 재저장을 거친다. 깊이는 쓰지 않는다.

## 6. 녹화 형식

```text
~/vla_dataset/<train|eval|grid>/<폴더>/episodes/ep_00000/
├─ rgb/00000.jpg ...   손목 컬러 640x480 (10 fps)
├─ data.npz            state(N,4) 팔로워 관절 실측, action(N,4) 팔로워 목표, timestamp, cam_t, leader_t  (rad, s)
└─ meta.json           success, task, fps 10, frames, raw_frames, skipped, timing(dt, image_age), follower_robot
```

- 10 Hz로 기록: 매 step 팔로워 관절(엔코더, 처짐 보정 없음, `team` 기준 rad), 그 step의 목표(=action), 가장 최근 카메라 frame.
- 이미지는 state보다 약 0.1 s 늦다(마지막 도착 frame). `cam_t`로 확인 가능.
- 저장 시 자동 자르기(`still_span`): 첫 움직임 전 정지 frame 1개, 마지막 움직임 뒤 정지 frame 5개(0.5 s)만 남김. 끝 0.5 s 정지 = "도착, 잡기로 넘김" 신호.
- `meta.timing`: `dt_max`, 긴·짧은 간격 비율, 같은 사진 반복 비율, 이미지 나이. `armcheck <폴더>`로 검사.

지시문(클래스별 3개): `approach the can` / `approach the bottle` / `approach the carton`. 시나리오 목록·목표 개수는 `~/vla_dataset/manifest.csv`(구글 시트와 같음), 진행은 `sh ~/vla_dataset/status.sh`.

## 7. 시연 방법

- 시작 자세(`x`) → 리더 잡고 `z` → `r` → 물체 **위쪽**을 감싸 닫기 직전 자세까지 **천천히 7~8초** → 잠깐 멈춤 → `s`.
- 한 frame 관절 이동 0.08 rad 이하 권장(빠르면 손목 카메라 블러). 마지막 구간 특히 천천히.
- 물체 방향: 서 있으면 앞면이 카메라 쪽, 누우면 긴 축이 로봇 쪽(`docs/figures/grid-placement-reference.jpg`).
- 배치: 시나리오 폴더(가운데·좌·우·가까이/멀리·눕힘…)와 5×5 격자(`docs/vla-grid-collection-plan.md`).

## 8. 학습으로

```bash
HF_HUB_OFFLINE=1 ~/.venvs/smolvla/bin/python learning/smolvla/to_lerobot.py ~/vla_dataset/train/* --arm-only --root <출력>
```

LeRobot v3.0(10 fps, AV1), `observation.state`(4), `action`(4), `observation.images.wrist`. 학습·실물 실험은 `docs/vla-approach-experiment-2026-12-07.md`.

## 9. 명령 요약

| 명령 | 용도 |
|---|---|
| `usb2dxl [포트]` | OpenCR에 usb_to_dxl 굽기 |
| `armhome [--write]` | 영점을 기준 팔 초기 자세에 맞추기 |
| `wizard` | DYNAMIXEL Wizard 2.0 |
| `armpair zero / calibrate / show` | 두 팔 차이 0 저장 / 같은 자세에서 저장 / 보기 |
| `armpair reboot` | 모터 하드웨어 오류 해제 |
| `sh ~/vla_dataset/record.sh <폴더>` | 녹화 대시보드 |
| `sh ~/vla_dataset/status.sh [split]` | 폴더별 진행 |
| `armcheck <폴더>` | 녹화 시간 정렬 검사 |
