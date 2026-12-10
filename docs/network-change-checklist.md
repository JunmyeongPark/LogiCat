# 네트워크가 바뀔 때 같이 바꿀 것 (PC ↔ Pi)

실물 로봇은 PC와 라즈베리파이(Pi)가 같은 Wi-Fi에서 ROS 2로 통신한다. 망(SSID)이 바뀌거나, 같은 망에서도 DHCP로 IP가 바뀌면 아래 설정을 **같이** 바꿔야 한다. 하나라도 빠지면 오류 없이 조용히 통신이 끊기거나 시계가 어긋난다.

- 1–4절: 바꿀 때 순서대로 따라 하는 체크리스트
- 5절: 우리 로봇(도메인 28, `robot:=team`) 값 예시
- 6절: 설정마다 왜 필요한지와 처음 설정하는 방법

`<PC IP>`, `<Pi IP>`, `<PC 호스트명>`, `<로봇 도메인>`은 각자 로봇의 값으로 바꿔 읽는다. 작성 2026-12-10.

## 1. 새 IP 알아내기

- PC: `ip -4 -br addr`(Wi-Fi 인터페이스 줄)
- Pi: Pi에서 `ip -4 -br addr show wlan0`. 원격으로는 `ssh <Pi 호스트명>.local`로 접속한다(6-5). mDNS가 안 되는 망이면 공유기 DHCP 목록을 보거나 모니터를 연결해서 확인한다.
- 둘이 **같은 서브넷**인지 확인한다. 유선 스위치는 쓰지 않고 **Wi-Fi를 쓴다**(6-7).

## 2. 같이 바꿀 것

| # | 어디 | 파일 / 설정 | 바꿀 내용 | 설명 |
|---|---|---|---|---|
| 1 | PC | `~/cyclonedds_logicat.xml` | `<Peer address>` 두 개(PC, Pi IP), 맨 위 주석 | 6-1 |
| 2 | Pi | `~/cyclonedds_logicat.xml` | 1번과 같은 내용. 인터페이스는 `wlan0` | 6-1 |
| 3 | 두 곳 | 망마다 둔 사본 `~/cyclonedds_logicat.<망>.xml` | 새 망이면 사본을 하나 만든다. 아는 망이면 사본을 `cyclonedds_logicat.xml`에 덮어쓴다 | 6-2 |
| 4 | Pi | `/etc/chrony/sources.d/<PC 호스트명>.sources` | mDNS 이름(`<PC 호스트명>.local`)으로 적었으면 **바꾸지 않는다.** 확인만 한다(4절 2번). IP로 적었으면 PC의 새 IP로 바꾼다 | 6-3 |
| 5 | PC | `/etc/chrony/conf.d/lan-server.conf` | 사설망(10.x, 172.16–31.x, 192.168.x)이면 그대로 둔다. 다른 대역이면 `allow`를 추가한다 | 6-3 |
| 6 | Pi | NetworkManager 프로필 | 새 SSID 프로필을 만들고 `autoconnect-priority`를 가장 높게 둔다. **새 망 접속을 확인한 뒤에** 예전 망을 낮춘다 | 6-4 |
| 7 | PC | `~/.ssh/config` | mDNS 이름이면 그대로 둔다. mDNS가 막힌 망이면 IP로 바꾼다 | 6-5 |
| 8 | 명령 | `tools/dev/real_estop.sh` 실행 인자 | `LOGICAT_DOMAIN`, `PC_IP`, `LOGICAT_WS`를 자기 값으로 준다 | 6-6 |

바꾸지 않아도 되는 것: `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, 지도, `yawcomp_localization_kit`의 `robot.env`(IP 없음).

## 3. 터미널 환경

ROS를 쓰는 모든 터미널(Pi bringup 포함)에서 아래를 실행한다.

```bash
export ROS_DOMAIN_ID=<로봇 도메인> RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds_logicat.xml
```

`~/.bashrc`에 다른 RMW(`rmw_fastrtps_cpp`), 도메인, 없는 cyclone 파일 경로가 있으면 그 값이 이긴다. 그러면 Pi와 연결되지 않는다. `echo $ROS_DOMAIN_ID $RMW_IMPLEMENTATION $CYCLONEDDS_URI`로 확인한다.

## 4. 바꾼 뒤 확인

1. **통신.** PC에서 `ros2 topic pub /net_check std_msgs/msg/String "{data: pc}" -r 1`을 켜고, Pi에서 `ros2 topic echo /net_check --once`로 받는지 본다. 반대 방향도 확인한다. 연결이 안 되면 `echo --once`가 오류 없이 멈춰 있기만 한다.
2. **시계.** Pi에서 `chronyc sources`를 보면 PC 줄 앞이 `^*`여야 한다. `chronyc tracking | grep "System time"`은 **0.1 s 이내**여야 하고, 정상이면 수 ms다.
3. **(선택) 대역폭**(카메라를 쓸 때만). PC에서 `iperf3 -s`, Pi에서 `iperf3 -c <PC IP>`. 카메라 color + depth는 약 27 Mbit/s다(6-8).
4. **지연.** bringup 뒤 PC에서 `/odom` 같은 50 Hz 토픽의 나이(지금 시각 − header 시각)와 수신 Hz를 본다.

## 5. 우리 로봇 값 (예시, 도메인 28 로봇)

| 항목 | 값 |
|---|---|
| 도메인 | 28 (bringup은 `robot:=team`) |
| PC | 호스트명 `pa28pc`, 인터페이스 `wlp128s20f3` |
| Pi | 호스트명 `pa28pi`, 인터페이스 `wlan0`, Pi chrony `server pa28pc.local iburst prefer` |
| 12-08 | KANT_PA1_15F: PC 10.2.170.56, Pi 10.2.170.57 |
| 12-09 | PA_Group3: PC 192.168.30.9, Pi 192.168.30.4 |
| 12-10 | PA_Group3: PC 192.168.30.9, **Pi 192.168.30.3** (같은 망인데 DHCP로 바뀜) |
| 12-10 확인 | 토픽 양방향 정상, Pi chrony가 PC를 `^*`로 사용, 시간 차 약 0.2–2 ms |
## 6. 설정마다 이유와 설정 방법

### 6-1. CycloneDDS unicast (`~/cyclonedds_logicat.xml`, PC·Pi 둘 다)

**이유.** 우리 Wi-Fi에서는 ROS 2 기본 발견 방식(멀티캐스트)이 통하지 않는다. Fast DDS로는 PC와 Pi가 서로를 찾지 못했다. 실패해도 오류가 나지 않고 `ros2 topic echo --once`가 그냥 멈춘다. 그래서 상대 IP를 직접 적는 unicast로 바꿨다. 대신 **IP가 바뀌면 이 파일도 바꿔야 한다.**

**설정 방법.** 두 기계에 같은 파일을 만든다. 인터페이스 이름만 다르다(PC는 `ip -br link`로 확인, Pi는 `wlan0`).
```xml
<?xml version="1.0" encoding="UTF-8"?>
<!-- PC <PC IP>, Pi <Pi IP> (Wi-Fi <SSID>). DHCP: update if the IPs change. -->
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain Id="any">
    <General>
      <Interfaces><NetworkInterface name="<인터페이스>"/></Interfaces>
      <AllowMulticast>false</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <MaxAutoParticipantIndex>50</MaxAutoParticipantIndex>
      <Peers>
        <Peer address="<PC IP>"/>
        <Peer address="<Pi IP>"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
```
Pi에 cyclone RMW가 없으면 `sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp`로 설치한다. 그리고 ROS를 쓰는 모든 터미널(Pi bringup 포함)에서 아래를 실행한다.
```bash
export ROS_DOMAIN_ID=<로봇 도메인> RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/cyclonedds_logicat.xml
```
`~/.bashrc`에 넣어도 된다. 다만 `.bashrc`에 다른 RMW나 도메인을 정하는 줄이 뒤에 있으면 그 값이 덮어쓴다. `echo $RMW_IMPLEMENTATION $CYCLONEDDS_URI`로 확인한다.

### 6-2. 망마다 둔 사본 (`~/cyclonedds_logicat.<망>.xml`)

**이유.** 자주 오가는 망이 몇 개 있다. 사본을 두면 망을 바꿀 때 파일을 다시 쓰지 않고 복사 한 번으로 끝난다.

**설정 방법.** `cp ~/cyclonedds_logicat.xml ~/cyclonedds_logicat.<망>.xml`로 저장한다. 바꿀 때는 `cp ~/cyclonedds_logicat.<망>.xml ~/cyclonedds_logicat.xml`이다. 같은 망에서도 DHCP로 IP가 바뀔 수 있다. 그러니 복사한 뒤 Peer IP가 지금 IP와 맞는지 확인한다.

### 6-3. 시간 동기: PC가 시간 서버, Pi가 PC를 따름 (chrony)

**이유.** TF, AMCL, collision_monitor, 상태기계 감시는 메시지 시각을 비교한다. PC와 Pi 시계가 어긋나면 데이터가 "오래됐다"고 버려진다. 12-02에 시계 차 0.19 s 때문에 좌표 변환이 무너진 일이 있었다. 기준은 이렇다.
- 0.1 s 넘으면 Cartographer와 Nav2가 실패한다.
- 0.2 s 넘으면 상태기계가 H06 FAULT를 낸다.
- control은 0.5 s보다 오래된 위치를 쓰지 않는다.

Pi가 인터넷 NTP만 쓰면 Wi-Fi 상태에 따라 수십 ms씩 어긋난다(12-07에 47 ms). 그래서 같은 망에 있는 PC를 기준 시계로 쓴다. PC는 **IP가 아니라 mDNS 이름(`<PC 호스트명>.local`)으로** 적는다. 그러면 IP가 바뀌어도 고칠 필요가 없다.

**설정 방법.**

PC(서버): `sudo apt install chrony`를 하고 `/etc/chrony/conf.d/lan-server.conf`를 만든 뒤 `sudo systemctl restart chrony`를 실행한다.
```
allow 10.0.0.0/8
allow 172.16.0.0/12
allow 192.168.0.0/16
local stratum 10
```
`allow`는 사설망에서 시간을 물어도 된다는 뜻이다. `local stratum 10`은 PC가 인터넷에 못 붙어도 자기 시계를 기준으로 계속 알려 주라는 뜻이다.

Pi(클라이언트): `/etc/chrony/sources.d/<PC 호스트명>.sources`를 만든 뒤 `sudo chronyc reload sources`를 실행한다.
```
server <PC 호스트명>.local iburst prefer
```
`.local` 이름은 두 기계 모두 `avahi-daemon`이 켜져 있어야 풀린다(`systemctl is-active avahi-daemon`). 이름이 안 풀리는 망이면 PC IP를 적고, IP가 바뀔 때마다 고친다.

확인: Pi에서 `chronyc sources`를 보면 PC 줄 앞이 `^*`(선택됨)여야 한다. `chronyc tracking | grep "System time"`은 수 ms 이내가 정상이다.

### 6-4. Pi Wi-Fi 우선순위 (NetworkManager)

**이유.** Pi는 모니터 없이 쓴다. 켰을 때 엉뚱한 망에 붙으면 PC에서 찾을 수 없다. 우선순위가 가장 높은 프로필에 먼저 붙는다.

**설정 방법.** Pi에서 실행한다.
```bash
sudo nmcli dev wifi connect "<SSID>" password "<암호>"        # 새 망 프로필 만들기(처음 한 번)
sudo nmcli con mod "<SSID>" connection.autoconnect-priority 20
sudo nmcli con mod "<예전 SSID>" connection.autoconnect-priority 0
nmcli -t -f NAME,AUTOCONNECT,AUTOCONNECT-PRIORITY con show     # 확인
```
**새 망에 붙는 것을 먼저 확인한 뒤에** 예전 망 우선순위를 내린다. 둘 다 실패하면 Pi에 원격으로 들어갈 수 없게 된다.

### 6-5. ssh 주소 (`~/.ssh/config`)

**이유.** IP는 DHCP로 바뀌지만 mDNS 이름은 그대로다. 이름으로 적으면 망이 바뀌어도 `ssh pi`가 계속 된다.

**설정 방법.**
```
Host pi
  HostName <Pi 호스트명>.local
  User <Pi 사용자>
```
`.local`이 안 풀리는 망이면 `HostName`에 IP를 적는다.

### 6-6. 비상 정지 스크립트 인자 (`tools/dev/real_estop.sh`)

**이유.** 이 스크립트에는 기본값으로 특정 로봇의 도메인과 PC IP(31, 10.2.150.180)가 들어 있다. 다른 로봇이나 다른 망에서 그대로 실행하면 엉뚱한 도메인에 명령을 보낸다. 그러면 아무것도 멈추지 않는다.

**설정 방법.** Pi에서 `LOGICAT_DOMAIN=<도메인> PC_IP=<PC IP> LOGICAT_WS=<Pi 워크스페이스> bash .../real_estop.sh`로 실행한다. 이 스크립트는 Nav2 목표만 취소한다. `logicat_control`로 달릴 때는 PC에서 `/estop`(`std_msgs/Empty`)을 먼저 보낸다.

### 6-7. 유선 대신 Wi-Fi

**이유.** 실험실 유선 스위치(10.2.15.x)는 IP 조각과 버스트 트래픽을 버린다. TCP가 1–2 Mbit/s밖에 안 나왔고, 카메라 영상(100 KB 단위)은 아예 오지 않았다. Wi-Fi에서는 100 KB × 10 Hz가 지나간다.

**설정 방법.** PC와 Pi를 같은 Wi-Fi에 붙이고, cyclone `NetworkInterface`를 Wi-Fi 인터페이스로 둔다.

### 6-8. 카메라 대역폭과 주행 (선택)

**이유.** Pi 카메라 color + depth(JPEG)는 약 27 Mbit/s다. Pi → PC 대역폭은 시간대에 따라 26–72 Mbit/s로 오갔다. 카메라가 업링크를 채우면 `/scan`, `/odom`, `/imu`도 큐에 밀려 늦게 온다. 그러면 PC에서 돌리는 위치 추정과 주행 제어가 흔들린다.

**설정 방법.** 망을 바꾸면 `iperf3 -c <PC IP>`(PC에서 `iperf3 -s`)로 Pi → PC 대역폭을 잰다. 카메라가 필요 없는 주행 시험은 bringup을 `camera:=false`로 띄운다.

### 6-9. Pi IP 고정 (선택)

**이유.** 같은 망에서도 Pi IP는 바뀐다(12-09 .4 → 12-10 .3). 그때마다 cyclone 파일 두 개를 고쳐야 한다.

**설정 방법.** 공유기 관리 화면에서 Pi MAC 주소에 IP를 예약(DHCP reservation)한다. 공유기를 만질 수 없으면 로봇을 켤 때마다 1절대로 IP부터 확인한다.
