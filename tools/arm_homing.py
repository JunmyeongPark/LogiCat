"""Make another arm read the reference arm's joint angles in the same physical pose (Homing Offset, addr 20).

Put the arm by hand in the reference initial pose, torque off, then:

    python3 tools/arm_homing.py                 # show present / target / new offset only
    python3 tools/arm_homing.py --write         # write Homing Offset and check

Present Position = actual + Homing Offset, so new offset = old offset + (target - present). The arm does not move.
Default targets are the reference arm's initial pose (degrees as DYNAMIXEL Wizard shows them, ID 11..15).
Every run is logged to ~/.config/logicat/homing_log.jsonl (old and new offsets, to undo).
Close DYNAMIXEL Wizard (Disconnect) first: it holds the port.
"""
import argparse
import json
import struct
import sys
import time
from datetime import datetime
from pathlib import Path

sys.path.insert(0, str(Path.home() / "logicat-teleop"))
from logicat_teleop import leader_follower as lf  # noqa: E402

DEG_PER_TICK = 360 / 4096
ADDR_HOMING, ADDR_TORQUE, ADDR_PRESENT, ADDR_MODE = 20, 64, 132, 11
POS_MODE_LIMIT = 1024  # Position / Current-based Position mode: Homing Offset only within +-1024 (90 deg)
REF_DEG = [270, 61, 266, 173.3, 109.7]


def i32(b):
    return struct.unpack("<i", bytes(b))[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", default="/dev/ttyACM0")
    ap.add_argument("--ids", type=int, nargs="+", default=[11, 12, 13, 14, 15])
    ap.add_argument("--deg", type=float, nargs="+", default=REF_DEG, help="target angles [deg], one per ID")
    ap.add_argument("--write", action="store_true", help="write the new Homing Offsets")
    a = ap.parse_args()
    if len(a.deg) != len(a.ids):
        sys.exit("--deg needs one value per --ids")
    bus = lf.Protocol2(lf.open_port(a.port))

    rows = []
    for i, d in zip(a.ids, a.deg):
        torque = bus.read(i, ADDR_TORQUE, 1)[0]
        old = i32(bus.read(i, ADDR_HOMING, 4))
        pres = i32(bus.read(i, ADDR_PRESENT, 4))
        tgt = round(d / DEG_PER_TICK)
        mode = bus.read(i, ADDR_MODE, 1)[0]
        new = old + tgt - pres
        if mode in (3, 5) and abs(new) > POS_MODE_LIMIT:  # larger values are ignored by the motor in these modes
            print(f"ID {i}: position mode {mode} allows Homing Offset +-{POS_MODE_LIMIT}; {new} clipped "
                  f"(use Extended Position mode 4 for the exact value)")
            new = max(-POS_MODE_LIMIT, min(POS_MODE_LIMIT, new))
        rows.append(dict(id=i, torque=torque, mode=mode, old=old, present=pres, target=tgt, new=new, deg=d))

    print(" ID  torque  present(deg)    target(deg)    homing old -> new")
    for r in rows:
        print(f"{r['id']:3d}  {'ON ' if r['torque'] else 'off'}    {r['present']:6d} ({r['present'] * DEG_PER_TICK:6.1f})"
              f"  {r['target']:6d} ({r['deg']:6.1f})  {r['old']:7d} -> {r['new']:7d}")
    if not a.write:
        print("\nnot written (add --write)")
        return
    if any(r["torque"] for r in rows):
        sys.exit("torque is ON on some motor: Homing Offset (EEPROM) can only be written with torque off. "
                 "Hold the arm, turn torque off (relaxarm or Wizard), and run again.")
    for r in rows:
        bus.write(r["id"], ADDR_HOMING, struct.pack("<i", r["new"]))
    time.sleep(0.1)
    print("\nafter:")
    ok = True
    for r in rows:
        p = i32(bus.read(r["id"], ADDR_PRESENT, 4))
        r["after"] = p
        good = abs(p - r["target"]) <= 3
        ok &= good
        print(f"{r['id']:3d}  present {p:6d} ({p * DEG_PER_TICK:6.1f} deg)  target {r['target']:6d}  {'OK' if good else 'CHECK'}")
    log = Path.home() / ".config/logicat/homing_log.jsonl"
    log.parent.mkdir(parents=True, exist_ok=True)
    with open(log, "a") as f:
        f.write(json.dumps(dict(time=datetime.now().isoformat(timespec="seconds"), port=a.port, rows=rows)) + "\n")
    print(f"logged -> {log}")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
