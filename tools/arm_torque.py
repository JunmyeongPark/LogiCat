"""relaxarm / holdarm: arm torque off, or on where the arm stands (joints 1-4 and gripper).

    python3 tools/arm_torque.py relax      # installed as `relaxarm`
    python3 tools/arm_torque.py hold       # installed as `holdarm`

If learning/teleop/leader_follower.py runs as leader on this machine it owns the OpenCR port, so the command goes to
it over UDP (127.0.0.1:5556, FREE/HOLD). If it runs as follower, the command is refused (press h or q in its
dashboard). Otherwise the arm is written directly: OpenCR control table (TurtleBot3 firmware, ID 200) or the motors
11-15 (usb_to_dxl bridge), whichever answers. Hold first sets the goal to the present pose, so nothing jumps.
"""
import argparse
import socket
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "learning" / "teleop"))
import leader_follower as lf  # noqa: E402


def running(role):
    """PIDs of python processes running leader_follower.py with this role (argv checked, not the command text, so a
    shell line that merely mentions it does not count)."""
    pids = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
        except OSError:
            continue
        args = [x.decode(errors="ignore") for x in argv if x]
        if args and "python" in Path(args[0]).name:
            for k, x in enumerate(args[:-1]):
                if x.endswith("leader_follower.py") and args[k + 1] == role:
                    pids.append(int(proc.name))
    return pids


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["relax", "hold"])
    ap.add_argument("--port", help="OpenCR serial port (default first /dev/ttyACM*)")
    ap.add_argument("--bus", choices=["auto", "opencr", "dxl"], default="auto")
    ap.add_argument("--baud", type=int, default=lf.MOTOR_BAUD, help="motor bus speed for --bus dxl")
    ap.add_argument("--udp-port", type=int, default=5555, help="leader stream port (commands go to this + 1)")
    a = ap.parse_args()

    if running("leader"):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.sendto(b"FREE" if a.action == "relax" else b"HOLD", ("127.0.0.1", a.udp_port + 1))
        print(f"{a.action}: sent to the running leader (see its log)")
        return
    if running("follower"):
        sys.exit(f"{a.action}: the follower owns the arm; press h (hold) or q (quit) in its dashboard first")

    arm = lf.connect(a.port, a.bus, a.baud)
    if a.action == "hold":
        arm.goal(arm.present_ticks())
        arm.torque(True)
    else:
        arm.torque(False)
    if isinstance(arm, lf.OpenCR):
        state = arm.read(lf.ADDR_TORQUE_JOINTS, 1)[0]
    else:
        state = [arm.bus.read(i, arm.TORQUE, 1)[0] for i in arm.IDS]
    print(f"{a.action}: torque now {state}")


if __name__ == "__main__":
    main()
