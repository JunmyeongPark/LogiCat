#!/usr/bin/env python3
"""TCP <-> serial bridge (one client at a time): exposes the OpenCR port for pyserial socket:// URLs.

Runs on the robot Pi (tools/pa01_vla.sh starts it): python3 ser_bridge.py /dev/ttyACM0 1000000 5555
The PC then opens socket://<pi>:5555 (learning/smolvla/robot_run.py --port)."""
import socket
import sys
import threading

import serial

dev, baud, port = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
ser = serial.Serial(dev, baud, timeout=0.005)
srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
srv.bind(("0.0.0.0", port))
srv.listen(1)
print(f"bridge {dev}@{baud} on tcp {port}", flush=True)
while True:
    conn, addr = srv.accept()
    conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    print("client", addr, flush=True)
    alive = [True]

    def ser_to_net():
        while alive[0]:
            data = ser.read(4096)
            if data:
                try:
                    conn.sendall(data)
                except OSError:
                    break

    t = threading.Thread(target=ser_to_net, daemon=True)
    t.start()
    try:
        while True:
            data = conn.recv(4096)
            if not data:
                break
            ser.write(data)
    except OSError:
        pass
    alive[0] = False
    t.join(1)
    conn.close()
    ser.reset_input_buffer()
    print("client gone", flush=True)
