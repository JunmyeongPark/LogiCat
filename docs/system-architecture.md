# 시스템 구조도 (실물, 2026-12-10 기준)

어떤 하드웨어가 어디에 붙고, 어떤 노드가 Pi(엣지 컴퓨터)와 PC(클라우드 컴퓨터, 노트북)에서 도는지, 그 사이를 무엇이 오가는지 정리했다. 기준은 `logicat_mission/launch/real.launch.py`(PC)와 `turtlebot3_manipulation_bringup/launch/robot.launch.py`·`yawcomp_localization_kit`(Pi)이다. 띄우는 순서는 [real-robot-bringup.md](real-robot-bringup.md)에 있다.

- 주행 중에는 Nav2 스택(planner·controller·BT navigator)과 Cartographer를 띄우지 않는다. Nav2에서는 AMCL·지도 서버·collision_monitor만 Pi에서 쓴다.
- Cartographer는 경기장 지도를 새로 만들 때만 PC에서 쓴다(구조도 밖).

## 1. 구조도

그림으로 보기: [웹 버전](html/diagrams/system-architecture.html), 브라우저로 열기

색: 회색 = 실제 하드웨어, 주황 = 브리지(변환·중계), 파랑 = 기존 패키지 노드(ROS 공식·벤더·ROBOTIS 포팅), 초록 = 팀이 새로 만든 노드, 노랑 = 사람. 화살표 글자는 토픽·액션·서비스 이름이고, **굵은 화살표는 Wi-Fi(DDS)로 Pi와 PC 사이를 오간다.** PC와 Pi 시계 차가 0.1 s를 넘으면 PC에서 Pi의 TF를 못 쓴다.

### 1-1. 배치: 하드웨어 → 브리지 → Pi → PC

```mermaid
flowchart TB
  classDef hw fill:#eceff1,stroke:#546e7a,color:#263238
  classDef bridge fill:#ffe0b2,stroke:#e65100,color:#3e2723
  classDef existing fill:#bbdefb,stroke:#1565c0,color:#0d47a1
  classDef new fill:#c8e6c9,stroke:#2e7d32,color:#1b5e20
  classDef user fill:#fff9c4,stroke:#f9a825,color:#3e2723
  subgraph HW["실제 하드웨어"]
    direction LR
    WHEEL["바퀴 DYNAMIXEL ×2<br/>(ID 1, 2)"]:::hw
    ARM["팔 DYNAMIXEL ×4 (ID 11–14)<br/>+ 그리퍼 ×1<br/>(OpenMANIPULATOR-X)"]:::hw
    IMUHW["IMU·배터리 전압<br/>(OpenCR 보드)"]:::hw
    LDS["LDS-03 LiDAR"]:::hw
    D435["손목 RealSense D435<br/>컬러 + 깊이"]:::hw
  end
  subgraph BR["브리지"]
    direction LR
    OPENCR["OpenCR (ID 200, 1 Mbps)<br/>turtlebot3_manipulation.opencr 펌웨어<br/>DYNAMIXEL TTL ↔ USB"]:::bridge
    USB2LDS["USB2LDS 보드<br/>LiDAR UART ↔ USB"]:::bridge
  end
  subgraph PI["Raspberry Pi 4 · 엣지 컴퓨터"]
    direction LR
    CM["ros2_control_node<br/>+ turtlebot3_manipulation_hardware<br/>+ 컨트롤러 6개"]:::existing
    COIN["coin_d4_driver"]:::existing
    RS["realsense2_camera"]:::existing
    RSP["robot_state_publisher"]:::existing
    LOC["위치 추정 kit<br/>scan_self_filter · scan_throttle · imu_odom"]:::new
    NAV["nav2 map_server · AMCL<br/>· collision_monitor"]:::existing
  end
  subgraph PC["PC · 클라우드 컴퓨터 (노트북 8 GB GPU)"]
    direction LR
    MISSION["mission_node<br/>(logicat_mission)"]:::new
    CONTROL["control_master<br/>(logicat_control)"]:::new
    DETECT["detect_server<br/>(logicat_perception)"]:::new
    DASH["mission_dashboard.py"]:::new
    RVIZ["RViz2"]:::existing
  end
  WHEEL <-->|TTL| OPENCR
  ARM <-->|TTL| OPENCR
  IMUHW --- OPENCR
  LDS --- USB2LDS
  OPENCR <-->|"USB /dev/ttyACM0"| CM
  USB2LDS -->|"USB /dev/ttyUSB0"| COIN
  D435 -->|USB 3| RS
  PI <==>|"Wi-Fi · DDS<br/>같은 ROS_DOMAIN_ID, 정적 피어"| PC
```

### 1-2. 위치 추정과 주행 명령 (Pi 중심)

```mermaid
flowchart LR
  classDef hw fill:#eceff1,stroke:#546e7a,color:#263238
  classDef bridge fill:#ffe0b2,stroke:#e65100,color:#3e2723
  classDef existing fill:#bbdefb,stroke:#1565c0,color:#0d47a1
  classDef new fill:#c8e6c9,stroke:#2e7d32,color:#1b5e20
  classDef user fill:#fff9c4,stroke:#f9a825,color:#3e2723
  subgraph PI["Pi"]
    direction LR
    COIN["coin_d4_driver"]:::existing
    CTRL["컨트롤러<br/>diff_drive · imu_broadcaster"]:::existing
    SSF["scan_self_filter<br/>몸 상자 + 2 cm 점 지움"]:::new
    THR["scan_throttle<br/>4 Hz"]:::new
    IODOM["imu_odom<br/>바퀴 거리 + 자이로 회전<br/>+ yaw_compensation, 50 Hz"]:::new
    MAPS["nav2 map_server<br/>(MAP)"]:::existing
    AMCL["nav2 AMCL"]:::existing
    CMON["nav2 collision_monitor<br/>감속 영역(TTC 1.2 s)만"]:::existing
  end
  subgraph PC["PC"]
    direction TB
    MISSION["mission_node"]:::new
    CONTROL["control_master"]:::new
  end
  COIN -->|/scan| SSF
  SSF -->|/scan_filtered| THR
  THR -->|/scan_amcl| AMCL
  MAPS -->|/map| AMCL
  SSF -->|/scan_filtered| IODOM
  CTRL -->|"/odom, /imu"| IODOM
  IODOM -->|"TF odom→base_footprint"| AMCL
  SSF -->|/scan_filtered| CMON
  CONTROL ==>|/cmd_vel_smoothed| CMON
  CMON -->|/cmd_vel| CTRL
  AMCL ==>|"TF map→odom"| MISSION
  CMON ==>|"/cmd_vel (막힘 감지)"| MISSION
  SSF ==>|"/scan_filtered (격자)"| MISSION
  MAPS ==>|/map| MISSION
```

### 1-3. 미션·제어·인지 (PC 중심)

```mermaid
flowchart LR
  classDef hw fill:#eceff1,stroke:#546e7a,color:#263238
  classDef bridge fill:#ffe0b2,stroke:#e65100,color:#3e2723
  classDef existing fill:#bbdefb,stroke:#1565c0,color:#0d47a1
  classDef new fill:#c8e6c9,stroke:#2e7d32,color:#1b5e20
  classDef user fill:#fff9c4,stroke:#f9a825,color:#3e2723
  USER(["사람"]):::user
  subgraph PC["PC"]
    direction LR
    DASH["mission_dashboard.py<br/>웹 127.0.0.1:8765"]:::new
    MISSION["mission_node (logicat_mission)<br/>하드웨어 상태기계 IDLE/RUN/FAULT<br/>+ planning_master: 미션·격자·A*"]:::new
    CONTROL["control_master (logicat_control)<br/>Pure Pursuit 주행 + 팔 IK·그리퍼"]:::new
    DETECT["detect_server (logicat_perception)<br/>바닥 물체 + 함 AprilTag"]:::new
    RVIZ["RViz2"]:::existing
  end
  subgraph PI["Pi"]
    direction TB
    RS["realsense2_camera"]:::existing
    ARMC["arm · gripper 컨트롤러<br/>joint_state · battery 브로드캐스터"]:::existing
    CMON["collision_monitor"]:::existing
  end
  USER --> DASH
  DASH -->|"/hw/start·stop·reset, /mission/reset (서비스)<br/>/estop"| MISSION
  MISSION -->|"/hw/state, /mission/state, /mission/events"| DASH
  DASH -->|/estop| CONTROL
  MISSION -->|"/track/goal, /arm/goal"| CONTROL
  CONTROL -->|"/track/status, /arm/status"| MISSION
  MISSION -->|"/detect (액션)"| DETECT
  MISSION -.->|"/planning_grid, /coverage"| RVIZ
  RS ==>|"컬러 compressed · 깊이 compressedDepth<br/>· camera_info"| DETECT
  RS ==>|camera_info| MISSION
  CONTROL ==>|"follow_joint_trajectory (액션)"| ARMC
  ARMC ==>|"/joint_states, /battery_state"| MISSION
  ARMC ==>|/joint_states| CONTROL
  CONTROL ==>|/cmd_vel_smoothed| CMON
```

## 2. 어디서 무엇이 도는가

| 위치 | 패키지 / 폴더 | 실행 파일 | 구분 |
|---|---|---|---|
| OpenCR | `turtlebot3_manipulation.opencr` 펌웨어 | – | ROBOTIS 기존 |
| Pi | `turtlebot3_manipulation_bringup` | `robot.launch.py` | ROBOTIS 포팅(수정) |
| Pi | `turtlebot3_manipulation_hardware` | ros2_control 플러그인 | ROBOTIS 포팅(robot별 관절 영점 보정 추가) |
| Pi | `turtlebot3_manipulation_description` | URDF·xacro (robot_state_publisher) | ROBOTIS 포팅(손목 D435 마운트 추가) |
| Pi | `ros2_controllers`, `controller_manager` | 컨트롤러 6개 | ROS 공식 |
| Pi | `vendor/coin_d4_driver`, `vendor/dynamixel_sdk` | `single_coin_d4_node` | 벤더 동봉 |
| Pi | `realsense2_camera` (apt) | 카메라 드라이버 | Intel 공식 |
| Pi | `yawcomp_localization_kit/` (빌드 안 함) | `run.sh localize`: `scan_self_filter.py`, `scan_throttle.py`, `imu_odom.py` | **팀 신규** |
| Pi | `nav2_amcl`, `nav2_map_server`, `nav2_collision_monitor` (apt) | kit이 함께 띄움 | ROS 공식 |
| PC | `logicat_mission` | `mission_node` | **팀 신규** |
| PC | `logicat_control` | `control_master` | **팀 신규** |
| PC | `logicat_perception` | `detect_server` | **팀 신규** |
| PC | `logicat_interfaces` | 메시지·액션 정의 | **팀 신규** |
| PC | `tools/dev/mission_dashboard.py` | 대시보드(rclpy + 표준 HTTP 서버) | **팀 신규** |
| PC | `rviz2` | 시각화 | ROS 공식 |
| PC (지도 만들 때만) | `turtlebot3_manipulation_cartographer` | Cartographer | ROBOTIS 포팅 |

## 3. 주요 인터페이스

| 이름 | 종류 · 타입 | 보내는 쪽 → 받는 쪽 |
|---|---|---|
| `/track/goal` | 토픽 `logicat_interfaces/TrackGoal` | mission_node → control_master (주행 목표·경로) |
| `/track/status` | 토픽 `TrackStatus` (transient_local) | control_master → mission_node (RUNNING·SUCCEEDED·commanding) |
| `/arm/goal`, `/arm/status` | 토픽 `ArmGoal`, `ArmStatus` | mission_node ↔ control_master (팔·그리퍼) |
| `/detect` | 액션 `Detect` | mission_node → detect_server |
| `/cmd_vel_smoothed` | 토픽 `TwistStamped` | control_master → collision_monitor |
| `/cmd_vel` | 토픽 `TwistStamped` | collision_monitor → diff_drive_controller (mission_node는 막힘 감지용으로 구독) |
| `/arm_controller/follow_joint_trajectory`, `/gripper_controller/follow_joint_trajectory` | 액션 | control_master → Pi 컨트롤러 |
| `/odom`, `/imu`, `/joint_states`, `/battery_state` | 토픽 | Pi 컨트롤러 → imu_odom·mission_node·control_master |
| `/scan` → `/scan_filtered` → `/scan_amcl` | 토픽 `LaserScan` | coin_d4 → scan_self_filter → scan_throttle → AMCL |
| `/map` | 토픽 `OccupancyGrid` | map_server → AMCL·mission_node |
| TF `map→odom` / `odom→base_footprint` / 로봇 링크 | TF | AMCL / imu_odom / robot_state_publisher |
| 카메라 압축 영상·`camera_info` | 토픽 | realsense2_camera → detect_server (`camera_info`는 mission_node도) |
| `/hw/state`, `/mission/state`, `/mission/events` | 토픽 | mission_node → 대시보드 |
| `/hw/start`, `/hw/stop`, `/hw/reset`, `/mission/reset` | 서비스 `std_srvs/Trigger` | 대시보드 → mission_node |
| `/estop` | 토픽 `std_msgs/Empty` | 대시보드·사람 → mission_node·control_master (FAULT H07, 바퀴 컨트롤러 끔) |

## 4. 알아 둘 점

- `odom→base_footprint` TF는 위치 추정 중에는 imu_odom이 낸다. kit이 시작할 때 diff_drive_controller의 TF를 끈다(`/odom` 토픽은 계속 나옴). kit을 끄면 이 TF가 없어진다.
- collision_monitor에는 정지 영역이 없고, scan_self_filter가 범퍼에 닿은 점을 지운다. 그래서 몸에 닿은 장애물을 밀고 갈 수 있고, mission_node의 막힘 감지(`/cmd_vel` 0이 2 s)도 걸리지 않는다(2026-12-10 주행 검증 box_line_2).
- 예전 그림 [docs/html/diagrams/overall-flow.html](html/diagrams/overall-flow.html)은 2026-12-02 판이다. Nav2·위치 추정·control이 없다.
