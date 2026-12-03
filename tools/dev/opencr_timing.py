"""Round-trip time of each OpenCR transaction the ros2_control driver uses (protocol 2.0, ID 200).
Writes only motionless values: heartbeat counter, zero wheel velocity, arm/gripper goals = present positions."""
import statistics as stat, struct, time
import serial

def crc16(data):
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc

def txrx(port, inst, params):
    body = bytes([0xFF, 0xFF, 0xFD, 0x00, 200]) + struct.pack('<H', len(params) + 3) + bytes([inst]) + params
    port.reset_input_buffer(); port.write(body + struct.pack('<H', crc16(body)))
    head = port.read(9)
    if len(head) < 9 or head[:4] != b'\xff\xff\xfd\x00':
        raise RuntimeError(f'no status packet: {head!r}')
    rest = port.read(struct.unpack('<H', head[5:7])[0] - 2)
    if head[8]:
        raise RuntimeError(f'OpenCR error 0x{head[8]:02x}')
    return rest[:-2]

read = lambda p, a, n: txrx(p, 0x02, struct.pack('<HH', a, n))
write = lambda p, a, data: txrx(p, 0x03, struct.pack('<H', a) + data)
with serial.Serial('/dev/ttyACM0', 1000000, timeout=0.2) as p:
    time.sleep(0.3)
    print('torque joints', read(p, 199, 1)[0], 'wheels', read(p, 149, 1)[0])
    joints = read(p, 224, 16); grip = read(p, 240, 4)
    print('present arm ticks', struct.unpack('<4i', joints), 'gripper', struct.unpack('<i', grip)[0])
    hb = [0]
    def heartbeat():
        hb[0] = (hb[0] + 1) % 256; write(p, 19, bytes([hb[0]]))
    tests = [
        ('read whole table (344 B)', lambda: read(p, 0, 344)),
        ('read 1 byte', lambda: read(p, 19, 1)),
        ('write heartbeat', heartbeat),
        ('write wheel velocity (0)', lambda: write(p, 150, bytes(24))),
        ('write arm goals (= present)', lambda: write(p, 200, joints)),
        ('write arm trigger', lambda: write(p, 220, b'\x01')),
        ('write gripper goal (= present)', lambda: write(p, 216, grip)),
        ('write gripper trigger', lambda: write(p, 221, b'\x01')),
    ]
    res = {}
    for name, fn in tests:
        ts = []
        for _ in range(40):
            t0 = time.perf_counter(); fn(); ts.append((time.perf_counter() - t0) * 1000)
            heartbeat() if name != 'write heartbeat' and _ % 10 == 0 else None
        res[name] = ts
        print(f'{name:32s} mean {stat.mean(ts):6.1f} ms  median {stat.median(ts):6.1f}  min {min(ts):5.1f}  max {max(ts):6.1f}')
    for label, seq in (('current write() (6 transactions)', ['write heartbeat', 'write wheel velocity (0)', 'write arm goals (= present)', 'write arm trigger', 'write gripper goal (= present)', 'write gripper trigger']),
                       ('wheels only', ['write wheel velocity (0)']), ('heartbeat + wheels', ['write heartbeat', 'write wheel velocity (0)'])):
        print(f'{label:32s} ~{sum(stat.mean(res[k]) for k in seq):6.1f} ms (+ read {stat.mean(res["read whole table (344 B)"]):.1f} ms)')
    print('torque after: joints', read(p, 199, 1)[0], 'wheels', read(p, 149, 1)[0], '| arm ticks now', struct.unpack('<4i', read(p, 224, 16)))
