#!/usr/bin/env python3
"""UDP multicast test between two hosts, sending and joining on a chosen interface address.

`ros2 multicast send/receive` cannot pick the interface. On a PC with Wi-Fi (default route) plus the robot
LAN (no gateway) its packets go out the Wi-Fi and the test fails although the robot LAN passes multicast
(2026-12-12). This script names the interface by its IPv4 address.

  receiver:  python3 net_multicast_test.py recv <own address on that LAN> [seconds, default 6]
  sender:    python3 net_multicast_test.py send <own address on that LAN>
  e.g. PC recv 192.168.50.10, then on the Pi:  ssh ... 'python3 - send 192.168.50.100' < net_multicast_test.py

Group 225.0.0.1:49150 (same as ros2 multicast), TTL 1, 5 packets. Prints each packet and the count.
"""
import socket
import sys
import time

GRP, PORT = '225.0.0.1', 49150

if len(sys.argv) < 3 or sys.argv[1] not in ('send', 'recv'):
    sys.exit(__doc__)
mode, ifip = sys.argv[1], sys.argv[2]
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
if mode == 'recv':
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(('', PORT))
    s.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, socket.inet_aton(GRP) + socket.inet_aton(ifip))
    s.settimeout(float(sys.argv[3]) if len(sys.argv) > 3 else 6)
    n = 0
    try:
        while True:
            data, addr = s.recvfrom(1024)
            n += 1
            print('  recv:', data.decode(), '<-', addr[0])
    except socket.timeout:
        pass
    print(f'  [{ifip}] received {n}')
else:
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
    s.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF, socket.inet_aton(ifip))
    for i in range(5):
        s.sendto(f'mc {i} from {ifip}'.encode(), (GRP, PORT))
        time.sleep(0.2)
    print(f'  [{ifip}] sent 5')
