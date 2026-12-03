# A1 실물 시험: 분류 → 그리퍼 Goal Current (2026-12-03)

**결론: 통과.** 세 종류 모두 분류가 맞았고, 확률 0.8 이상이면 해당 Goal Current가 드라이버에 적용됐다. 확률이 기준보다 낮으면 적용하지 않았다. 팔은 움직이지 않는다.

## 조건
- 로봇: 이 로봇(관절 오프셋 0), Pi bringup `control/vla`, 관측 자세 `observe` (0, -0.446, -1.072, 1.985)
- 통신: Wi-Fi KANT_15F, CycloneDDS unicast
- 명령: `learning/smolvla/floor_classify.py --apply` (기본 `--min-prob 0.8`)
- 확인: Pi bringup 로그의 `Set gripper goal current: N raw`

## 결과
| 물체 | 횟수 | 분류 | 적용 | 비고 |
|---|---|---|---|---|
| 캔 (cola) | 3 | can 3/3 | 90 ×3 | |
| 페트 (pokemon) | 3 | bottle 3/3 | 90 ×3 | 1회는 물체를 못 찾아 다시 찍음 |
| 종이팩 (chocoemon) 눕힘 | 2 | carton 2/2 | 60 ×2 | |
| 종이팩 세움 | 3 | carton 0.95~0.96 | 60 ×3 | 다시 찍은 결과, 아래 참고 |
| 종이팩 세움, `--min-prob 0.99` | 1 | carton 0.95 | 적용 안 함 | `low probability carton 0.95 < 0.99` |

종이팩 세움 3회 결과: xyz(카메라 기준) 약 (0.06, -0.04, 0.50) m, 상자 맞춤 51x32x120 mm 등, fit 1.00.

## 확인 못 한 것
- 첫 시도에서 세운 종이팩 2회(사진 003, 004)는 carton으로 분류됐는데 Goal Current 로그가 없었다. 화면 출력을 저장하지 않아 원인(확률 미달인지 다른 이유인지)을 모른다. 다시 찍은 3회는 모두 적용됐다.
- 사진 번호가 실행마다 000부터 다시 시작해 앞 실행 사진을 덮어쓴다. 시험할 때는 `| tee`로 출력을 남긴다.
- `xyz`는 카메라 광학 좌표다. 로봇 몸체 기준 위치로 바꾸는 것은 아직 없다(`tools/camera_pose.py` FK로 가능).

## 손목 jaw 마스크
`tools/wrist_jaw_mask.png`는 팀원 로봇에서 만든 것이다. 이 로봇의 관측 자세 crop(015~017)을 사용자가 눈으로 보고 마스크 위치가 맞다고 확인했다(2026-12-03). 픽셀 단위 비교는 하지 않았다.
