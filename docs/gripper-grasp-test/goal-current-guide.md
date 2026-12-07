# 그리퍼 쥐는 힘(Goal Current) 조절 가이드

> **3줄 요약**
> 1. 그리퍼 모터를 **"Current-based Position Control Mode"**로 바꾸면, Goal Current 값이 **쥐는 힘의 상한**이 된다.
> 2. 이 값은 bringup 중에 `ros2 param set`으로 바꿀 수 있다. 시험 결과 **종이팩 60 raw, 페트·캔 90 raw**를 쓰기로 했다. 이 로봇에서는 90 raw가 실제 최대다.
> 3. 다른 로봇에 적용하려면 **모드를 바꾸고, 그리퍼 열림·닫힘 tick을 그 로봇에서 직접 재야 한다.**

대상 로봇은 TurtleBot3 Waffle + OpenMANIPULATOR-X이다. 그리퍼 모터는 XM430-W350(ID 15)이고, Pi에서 OpenCR(`/dev/ttyACM0`)을 거쳐 제어한다. 코드는 브랜치 `feat/gripper-current`에 있다.

---

## 1. 왜 했나

과제는 바닥에 놓인 **캔, 페트, 종이팩**을 주워 분리수거함에 넣는 것이다. 물품마다 알맞은 힘이 다르다.

| 힘이 약하면 | 힘이 세면 |
|---|---|
| 물품이 미끄러지거나 떨어진다 | 종이팩이 찌그러진다 |

그런데 원래 설정에서는 쥐는 힘을 조절할 수 없었다.

- 그리퍼 모터가 **"Extended Position Control Mode(Multi-turn)"**(모드 4)였다. 이 모드는 목표 위치로만 가고, 전류(= 힘)는 제한하지 않는다.
- 기존 코드가 Goal Current 80을 써 넣고 있었지만, **모드 4에서는 Goal Current가 쓰이지 않는다.** 실제로는 아무 효과가 없었다.

## 2. 개념: Goal Current로 힘을 정하는 원리

| 용어 | 뜻 |
|---|---|
| Operating Mode | 모터가 무엇을 목표로 움직일지 정하는 설정(주소 11). 위치, 속도, 전류 등이 있다 |
| Current-based Position Control Mode (모드 5) | **목표 위치로 가되, 전류는 Goal Current 이하로 쓴다** |
| Goal Current (주소 102) | 모드 5에서 쓸 수 있는 전류의 상한. 단위 raw, **1 raw = 2.69 mA** |
| 정상 전류 | 물체를 쥐고 멈춘 뒤의 모터 전류. 쥐는 힘에 비례한다 |

모드 5에서 그리퍼에 "끝까지 닫아라"라고 명령하면 이렇게 동작한다.

1. jaw가 닫히다가 물체에 닿는다.
2. 더 닫으려고 전류를 올리지만, **Goal Current에서 멈춘다.**
3. 그 전류만큼의 힘으로 물체를 계속 쥔다.

그러니까 **Goal Current ≈ 쥐는 힘의 상한**이다. 값을 물품에 맞게 고르면 "찌그러지지 않고, 빠지지 않는" 힘으로 잡을 수 있다.

## 3. 무엇을 바꿨나

### 3-1. 그리퍼 모터 모드 변경 (DYNAMIXEL Wizard 2.0)

| | Wizard에 보이는 이름 | 번호 |
|---|---|---|
| 바꾸기 전 | Extended Position Control Mode(Multi-turn) | 4 |
| 바꾼 후 | **Current-based Position Control Mode** | 5 |

Wizard는 모드를 번호가 아니라 **이름**으로 보여 준다. 절차는 [5장](#5-내-로봇에-적용하는-순서)에 있다.

### 3-2. 드라이버(ros2_control 하드웨어 플러그인) 변경

그리퍼 힘과 직접 관련된 변경은 이렇다.

| 변경 | 내용 |
|---|---|
| 전류 읽기 | 그리퍼 모터의 현재 전류를 `gripper_left_joint/effort`로 내보낸다. 단위는 **A**(N이 아님). `/joint_states`의 effort로 볼 수 있다 |
| Goal Current 설정 | 시작할 때: 환경 변수 `LOGICAT_GRIPPER_GOAL_CURRENT=<raw>`(기본 80). 실행 중: `ros2 param set /turtlebot3manipulationsystem gripper_goal_current <raw>`. 허용 범위는 0~300이다. 환경 변수 값이 범위를 벗어나면 경고와 함께 잘려서 적용되고, `ros2 param set` 값이 벗어나면 거부된다. 적용되면 bringup 로그에 `Set gripper goal current: N raw (x.xxx A)`가 찍힌다 |
| 그리퍼 tick 매핑 | `robot:=mine`(이 로봇)에서만. 손으로 잰 tick(열림 **1586**, 닫힘까지 범위 **1637**)을 명령값 **0.019(완전 열림) ~ −0.010(완전 닫힘)**에 맞췄다. 예전 변환에서는 −0.010을 줘도 실제 범위의 **55%**만 닫혀서 종이팩을 잡지 못했다 |

이 그리퍼는 열린 위치에서 **어느 방향으로 돌려도 닫히는** 구조다. 그래서 드라이버는 bringup이 시작될 때 jaw가 있던 쪽으로 계속 닫는다. 재부팅 뒤 tick이 한 바퀴(0~4095) 안으로 다시 읽히는 경우도 처리한다.

### 3-3. 함께 바뀐 것 (힘과는 무관, 주의만)

- **bringup을 켜면 팔이 움직인다.** 컨트롤러가 켜지기 전에 팔이 준비 자세 (0, −1, 0.7, 0.3)(`arm_ready_positions`, MoveIt home)로 천천히 이동한다. 2026-12-07에 예전 `home_pose`·`LOGICAT_HOME_POSE`를 대신했다.
- 관절 한계는 bringup 인자 `robot`(기본 `mine`)으로 정해진다. `mine`은 joint1 ±0.9π, joint3 하한 −1.08, `team`은 joint1 ±1.52다.
- **bringup을 끄면 팔이 접힌 휴식 자세(`arm_rest_positions`)로 간 뒤 토크가 꺼진다.** 토크가 꺼지면 처질 수 있으니 끄기 전에 팔을 받쳐야 한다.

## 4. 실험과 결과 (2026-12-03, 연습 회차)

### 방법

`tools/gripper_sweep.py`(Pi)로 진행했다.

1. bringup을 한 번 켠다.
2. Goal Current를 약한 값부터 올린다(30, 60, 90, 120, 160, 200, 250, 300 raw). 단계마다 파라미터로 바꾸고, 로그로 적용됐는지 확인한다.
3. 물품마다 열기 → 물품 놓기 → 끝까지 닫기 → 전류 기록을 한다.
4. 사람이 손으로 당기거나 흔들어 보고 판정한다: **o 안정 / s 미끄러짐·이탈 / c 찌그러짐**.
5. 찌그러진 물품은 다음 단계부터 뺀다. 판정 없이 20초가 지나면 그리퍼를 자동으로 연다(발열 방지).

리포트와 그래프는 `tools/gripper_report.py`(PC)로 만들었다. 상세 결과는 [2026-12-03/report.md](2026-12-03/report.md)에 있다.

### 결과

| 물품 | 30 raw | 60 raw | 90 raw | 120 raw 이상 |
|---|---|---|---|---|
| 종이팩 세움 | o | o | **c** | (생략) |
| 종이팩 눕힘 | o | o (경계: "살짝 찌그러지려는 듯") | **c** | (생략) |
| 페트 | s | o | o | o (실제 전류는 90) |
| 캔 | o | o | o | o (실제 전류는 90) |

![설정값 대비 측정 전류](2026-12-03/current_vs_goal.png)

그래프에서 점선은 "측정 전류 = 설정값"인 선이다. 90 raw까지는 측정 전류가 점선 위에 있다. 즉 **설정한 만큼 힘이 들어갔다.**

### 이 로봇의 실효 최대는 90 raw

- 120~300 raw로 설정해도 실제 전류는 **0.242 A(= 90 raw)에서 멈췄다.** 페트와 캔 모두 같았다.
- OpenCR 펌웨어는 Goal Current 값을 제한하지 않고 그대로 모터에 쓴다. 그래서 모터 레지스터의 상한(Current Limit(38) 또는 PWM Limit(36))이 원인일 것으로 추정한다.
- **원인은 조사하지 않기로 했다.** 90 raw보다 큰 값은 효과가 없으니 쓰지 않는다.

### 결정한 값

| 재질 | Goal Current | 이유 |
|---|---|---|
| 종이팩 (paper) | **60 raw (0.161 A)** | 90에서 찌그러짐 |
| 페트 (plastic) | **90 raw (0.242 A)** | 물을 가득 채우고 뚜껑을 닫아 쓰므로 최대값. 단, 시험한 페트가 물이 찬 상태였는지는 기록되지 않았다 |
| 캔 (can) | **90 raw (0.242 A)** | 시험 범위 전체에서 안정 |

## 5. 내 로봇에 적용하는 순서

> ⚠️ **그리퍼 tick(열림 1586, 범위 1637)은 이 문서의 로봇에서만 맞는 값이다.** 다른 로봇에 그대로 쓰면 그리퍼가 덜 닫히거나 엉뚱한 방향으로 움직인다. 반드시 2단계에서 직접 재야 한다.

### 1단계: 그리퍼 모드를 "Current-based Position Control Mode"로 바꾸기

준비물은 DYNAMIXEL Wizard 2.0이 깔린 x86 PC다. U2D2가 없으면 OpenCR을 USB 변환기로 쓴다. 이 작업 중에는 ROS bringup을 쓸 수 없다.

1. Pi에서 bringup을 끈다(팔을 받친다).
2. OpenCR에 **usb_to_dxl** 예제를 올리고(Arduino IDE: 예제 → OpenCR → 10.Etc → usb_to_dxl), OpenCR USB를 PC에 연결한다.
3. Wizard에서 `Tools > Options`(F4)를 열고 Protocol 2.0, 해당 포트, baudrate 1 Mbps를 고른 뒤 `OK`를 누른다.
4. `Device > Scan`으로 검색하고, 왼쪽 목록에서 **ID 15**를 고른다.
5. **토크가 꺼져 있는지 확인한다.** Operating Mode는 EEPROM 영역이라 Torque Enable(64)이 0일 때만 써진다.
6. 가운데 열 컨트롤 테이블의 **Operating Mode(11)**에서 **"Current-based Position Control Mode"**를 골라 적용한다. 값을 직접 입력했다면 Enter를 눌러야 적용된다.
   <!-- TODO: Wizard 화면 캡처 넣기 (Operating Mode 항목을 고르는 화면) -->
7. 다시 확인해서 이 이름으로 바뀌었으면 성공이다.
8. **바꾼 직후 토크를 켜지 않는다.** 모드를 바꾸면 Goal Current가 Current Limit 값(기본 1193 raw ≈ 3.2 A)으로, Goal PWM이 PWM Limit 값으로 초기화된다. Profile Velocity와 Acceleration은 0이 되고, 게인도 다시 설정된다. 이 상태로 토크를 켜면 그리퍼가 최대 힘으로 움직일 수 있다. bringup을 켜면 드라이버가 Goal Current와 프로파일을 다시 써 준다.
9. **원래 펌웨어(`turtlebot3_manipulation.opencr`)를 복구한다.** OpenCR USB를 Pi에 다시 연결하고, ROBOTIS의 `opencr_update` 도구로 올린다. 이 문서의 로봇에서는 `~/opencr_firmwares/opencr_update`에 있다.
   ```bash
   cd ~/opencr_firmwares/opencr_update
   ./update.sh /dev/ttyACM0 turtlebot3_manipulation.opencr
   ```
   복구가 끝나면 bringup 로그에 `OpenCR Model Number 20480`이 찍히는지 확인한다.

> Wizard 매뉴얼에는 Operating Mode를 바꾸는 화면 절차가 따로 나와 있지 않다. 6번의 화면 모양은 Wizard 버전에 따라 다를 수 있다.

### 2단계: 내 그리퍼의 열림·닫힘 tick 재기

bringup이 꺼진 상태(그리퍼 토크 꺼짐)에서 한다.

아래 스크립트는 OpenCR 제어 테이블의 그리퍼 현재 위치(주소 240)만 읽는다(쓰기 없음). `dynamixel_sdk` 파이썬 모듈이 필요하므로, LogiCat 워크스페이스를 빌드하고 source한 뒤 실행한다.

```bash
source ~/LogiCat_ws/install/setup.bash
cat > /tmp/gripper_tick.py <<'PY'
from dynamixel_sdk import PacketHandler, PortHandler
port = PortHandler('/dev/ttyACM0')
assert port.openPort() and port.setBaudRate(1000000)
tick, res, err = PacketHandler(2.0).read4ByteTxRx(port, 200, 240)  # OpenCR ID 200, gripper present position
print('gripper tick =', tick - 2**32 if tick >= 2**31 else tick, '' if res == 0 else f'(comm error {res})')
port.closePort()
PY
# 그리퍼를 손으로 끝까지 연 상태에서
python3 /tmp/gripper_tick.py     # → 열림 tick
# 손으로 끝까지 닫은 상태에서
python3 /tmp/gripper_tick.py     # → 닫힘 tick
```

- 위 스크립트는 음수도 바로 보여 준다. 다른 도구로 읽어서 `4294967245`처럼 아주 큰 값이 나오면 음수다. 2³²(4294967296)를 빼서 읽는다. 예: 4294967245 → **−51**.
- 범위 = |닫힘 − 열림|. 이 문서의 로봇은 열림 1586, 닫힘 −51이라 범위가 1637이었다.
- `turtlebot3_manipulation_description/ros2_control/turtlebot3_manipulation_system.ros2_control.xacro`에서 두 값을 바꾼다.
  ```xml
  <param name="dxl_gripper_open_tick">열림 tick</param>
  <param name="dxl_gripper_closed_tick">열림 tick + 범위</param>
  ```
  드라이버는 두 값의 **차이(범위)만** 쓴다. 닫는 방향은 시작할 때 jaw 위치로 정한다.
- 그리퍼를 다시 조립하면 다시 잰다.

### 3단계: 빌드하고 확인하기

Pi에서 팔 관련 패키지 5개만 빌드하는 예다. 이 문서의 로봇은 `~/LogiCat_ws/src/LogiCat`에 clone했다. 시뮬레이터용 `vendor/topic_based_ros2_control`과 `turtlebot3_manipulation_moveit_config`는 Pi에서 쓰지 않으므로 각 폴더에 `COLCON_IGNORE` 파일을 만들어 빌드에서 뺐다.

```bash
cd ~/LogiCat_ws/src/LogiCat && git fetch origin && git switch feat/gripper-current
touch vendor/topic_based_ros2_control/COLCON_IGNORE turtlebot3_manipulation_moveit_config/COLCON_IGNORE
cd ~/LogiCat_ws && source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --parallel-workers 1 \
  --packages-select dynamixel_sdk coin_d4_driver turtlebot3_manipulation_hardware \
                    turtlebot3_manipulation_description turtlebot3_manipulation_bringup \
  --cmake-args -DBUILD_TESTING=OFF
source ~/LogiCat_ws/install/setup.bash
ros2 launch turtlebot3_manipulation_bringup robot.launch.py mode:=hardware
```

- 새 터미널마다 `source ~/LogiCat_ws/install/setup.bash`를 먼저 한다. 안 하면 패키지를 찾지 못한다.
- 같은 `ROS_DOMAIN_ID`를 쓰는 터미널끼리만 토픽이 보인다.

로그에서 다음 두 줄을 확인한다.
- `Gripper ticks: open <열림> -> 0.019 m, closed <닫힘> -> -0.010 m`
- `Set gripper goal current: 80 raw (0.215 A). Effective only in Operating Mode 5`

다른 터미널에서 `ros2 topic echo /joint_states`를 보면 `gripper_left_joint`의 effort 값이 그리퍼 전류(A)다. 다른 관절의 effort는 비어 있거나 NaN이다.

### 4단계(선택): 내 로봇에서 같은 시험 하기

```bash
python3 ~/LogiCat_ws/src/LogiCat/tools/gripper_sweep.py --objects carton_up carton_side pet can --kind practice
```

결과 폴더(`~/grip_runs/<회차>`)를 PC로 가져와 `python3 tools/gripper_report.py <회차 폴더>`를 실행하면 리포트가 생긴다. 사용법은 [README](README.md)에 있다.

## 6. 재질에 따라 힘을 바꾸는 방법

> **아직 구현되지 않았다.** 아래는 연결 방법이다. 지금 VLA 코드는 로봇에 명령을 보내지 않는다.

현재 VLA 흐름(`learning/smolvla/live_wrist.py`)은 이렇다.

1. 손목 카메라 영상을 보고 언어 경로가 재질을 **plastic / paper / can** 중 하나로 판단한다(`parse_material`, `learning/smolvla_branch.py`의 `MATERIALS`).
2. `material_to_task`로 SmolVLA 작업 문장("pick the paper item and place it in the paper bin")을 만든다.
3. 행동(action chunk)을 계산하지만 **출력만 하고 로봇에는 보내지 않는다.**

재질별 힘은 **1과 3 사이**에 끼우면 된다. 재질이 정해지면, 집기 전에 Goal Current를 바꾼다.

```python
import subprocess

# 4장 시험 결과 (raw, 1 raw = 2.69 mA). 이 로봇의 실효 최대는 90.
GOAL_CURRENT_BY_MATERIAL = {'paper': 60, 'plastic': 90, 'can': 90}

def set_grip_for(material: str) -> None:
    raw = GOAL_CURRENT_BY_MATERIAL[material]
    subprocess.run(['ros2', 'param', 'set', '/turtlebot3manipulationsystem',
                    'gripper_goal_current', str(raw)], check=True)
```

- 그리퍼가 물체를 **쥐기 전에** 바꿔야 한다. 쥔 상태에서 바꿔도 다음 제어 주기부터 적용되지만, 힘이 갑자기 바뀐다.
- 재질 판단이 실패하면(`parse_material`의 `ok`가 False) 가장 약한 값(60)을 쓰는 편이 안전하다. 찌그러뜨리는 것보다 놓치는 쪽이 복구하기 쉽다.
- 로봇 실행 노드가 이미 rclpy 노드라면 `subprocess` 대신 rclpy 파라미터 클라이언트(`rclpy.parameter_client.AsyncParameterClient`)를 써도 된다.

## 7. 한계와 주의

- **실효 최대는 90 raw(0.242 A)다.** 원인은 조사하지 않았다. 90을 넘는 값은 효과가 없다.
- 그리퍼 **위치 값은 명령 단위**(0.019~−0.010)다. 실제 jaw 폭(mm)이 아니다.
- 판정은 사람이 손으로 당겨 보고 매긴 **연습 회차**다. 평가용 시험(`--kind eval`)은 아직 하지 않았다. 판정 기준을 먼저 글로 정하고 해야 한다.
- 같은 자세로 오래 꽉 쥐면 모터가 뜨거워질 수 있다(XM430 온도 한계 80 °C).
- bringup을 켜면 팔과 그리퍼에 토크가 들어가고 팔이 시작 자세로 움직인다. 주변을 비운다.
- bringup을 끄면 팔 토크가 꺼져서 팔이 처진다. 받친다.
- usb_to_dxl을 올린 상태에서는 ROS가 동작하지 않는다. Wizard 작업 후에는 반드시 펌웨어를 복구한다.

## 8. 용어 정리

| 용어 | 설명 |
|---|---|
| raw | DYNAMIXEL 레지스터 값의 단위. 전류는 1 raw = 2.69 mA |
| tick | 모터 위치 단위. 한 바퀴 = 4096 tick |
| EEPROM 영역 | 전원을 꺼도 유지되는 설정 영역. Operating Mode가 여기에 있다. 토크가 꺼져 있을 때만 쓸 수 있다 |
| OpenCR | TurtleBot3의 제어 보드. Pi와 모터 사이에서 명령을 전달한다 |
| usb_to_dxl | OpenCR을 USB-DYNAMIXEL 변환기로 쓰게 하는 예제 펌웨어 |
| effort | ros2_control의 상태 값 이름. 여기서는 그리퍼 전류(A)를 담는다 |
| bringup | 로봇 드라이버와 컨트롤러를 켜는 launch (`robot.launch.py`) |

## 출처

- DYNAMIXEL Wizard 2.0 매뉴얼: https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_wizard2/
- XM430-W350 매뉴얼(Operating Mode 이름, EEPROM 쓰기 조건, 모드 변경 시 초기화): https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/
- 시험 결과: [2026-12-03/report.md](2026-12-03/report.md), 원본 데이터 `2026-12-03/data/`
- 코드: 커밋 `2d30dbc`(드라이버·xacro), `3fa113c`(시험 도구·결과)
