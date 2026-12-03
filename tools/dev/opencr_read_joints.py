"""READ-ONLY: present arm/gripper positions and torque flags from OpenCR (Dynamixel protocol 2.0, ID 200).
Sends only READ (0x02) instructions; no write, no torque change. Run on the Pi with no ROS launch using the port."""
import math, struct, time
import serial

def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def read(port, addr, length, dxl_id=200):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id]) + struct.pack('<H', 7) + bytes([0x02]) + struct.pack('<HH', addr, length)
    port.reset_input_buffer(); port.write(body + struct.pack('<H', crc16(body)))
    head = port.read(9)
    if len(head) < 9 or head[:4] != b'\xff\xff\xfd\x00':
        raise RuntimeError(f'no status packet: {head!r}')
    rest = port.read(struct.unpack('<H', head[5:7])[0] - 2)
    if head[8]:
        raise RuntimeError(f'OpenCR error 0x{head[8]:02x}')
    return rest[:-2]

with serial.Serial('/dev/ttyACM0', 1000000, timeout=0.3) as p:
    time.sleep(0.2)
    tj, tw = read(p, 199, 1)[0], read(p, 149, 1)[0]
    print(f'torque joints={tj} wheels={tw}')
    for k in range(5):
        ticks = struct.unpack('<5i', read(p, 224, 20))
        rad = [(t - 2048) * math.pi / 2048 for t in ticks]
        print('ticks', ticks, '| joint1-4 rad', [round(r, 4) for r in rad[:4]],
              'deg', [round(math.degrees(r), 1) for r in rad[:4]], '| gripper m', round(rad[4] * -0.015, 4))
        time.sleep(0.2)
