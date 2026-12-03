"""READ-ONLY: OpenCR ID 200 ping (model, firmware version), uptime, manipulator flags, goal/present arm positions.
Sends only PING (0x01) and READ (0x02); no writes."""
import math, struct, time
import serial

def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def txrx(port, inst, params=b'', dxl_id=200):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, dxl_id]) + struct.pack('<H', len(params) + 3) + bytes([inst]) + params
    port.reset_input_buffer(); port.write(body + struct.pack('<H', crc16(body)))
    head = port.read(9)
    if len(head) < 9 or head[:4] != b'\xff\xff\xfd\x00':
        raise RuntimeError(f'no status packet: {head!r}')
    rest = port.read(struct.unpack('<H', head[5:7])[0] - 2)
    if head[8]:
        raise RuntimeError(f'OpenCR error 0x{head[8]:02x}')
    return rest[:-2]

read = lambda p, a, n: txrx(p, 0x02, struct.pack('<HH', a, n))
rad = lambda t: (t - 2048) * math.pi / 2048
with serial.Serial('/dev/ttyACM0', 1000000, timeout=0.3) as p:
    time.sleep(0.2)
    model, fw = struct.unpack('<HB', txrx(p, 0x01))
    print(f'ping: model {model}, firmware version {fw}')
    print('addr 0..9 raw:', list(read(p, 0, 10)))
    print('millis', struct.unpack('<I', read(p, 10, 4))[0], '| connect_ROS2', read(p, 15, 1)[0], 'connect_manipulator', read(p, 16, 1)[0],
          '| torque wheels', read(p, 149, 1)[0], 'joints', read(p, 199, 1)[0])
    for name, addr in (('goal', 200), ('present', 224)):
        t = struct.unpack('<5i', read(p, addr, 20))
        print(f'{name:7s} ticks {t} | joint1-4 deg {[round(math.degrees(rad(x)), 1) for x in t[:4]]} rad {[round(rad(x), 4) for x in t[:4]]} | gripper m {round(rad(t[4]) * -0.015, 4)}')
    print('profile acc joints', struct.unpack('<5i', read(p, 284, 20)), 'vel', struct.unpack('<5i', read(p, 308, 20)))
