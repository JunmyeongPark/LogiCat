"""armpair: make the follower arm (OpenCR on this machine) take the leader arm's pose, without zero offsets.

    armpair calibrate   # both arms in the same pose now: save the joint difference follower - leader and the joint
                        # range taken from the leader (leader limits + difference); the follower uses it too
    armpair match       # move the follower slowly to the leader's present pose (+ saved difference), then hold
    armpair show        # print both poses and the saved difference

Needs the leader running (learning/teleop/leader_follower.py leader, streaming to this machine) and the follower
NOT running (it owns the OpenCR port and the stream port; use its c / m keys instead). The difference is saved in
~/.config/logicat/arm_pair.json and the follower uses it for x (start pose) and m.
"""
import argparse
import socket
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "learning" / "teleop"))
import leader_follower as lf  # noqa: E402


def leader_pose(port, timeout=2.0):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(("0.0.0.0", port))
    except OSError:
        sys.exit("stream port busy: the follower is running; use its c / m keys")
    sock.settimeout(timeout)
    try:
        data, _ = sock.recvfrom(64)
    except socket.timeout:
        sys.exit("no leader packets: start the leader (leader_follower.py leader --follower <this IP>)")
    return np.array(lf.PACKET.unpack(data)[2:])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=["calibrate", "match", "show"])
    ap.add_argument("--robot", choices=sorted(lf.ROBOT_OFFSETS), default="mine", help="follower robot offsets")
    ap.add_argument("--leader-robot", choices=sorted(lf.ROBOT_OFFSETS), default="mine",
                    help="leader robot (its joint limits + the difference become the saved range)")
    ap.add_argument("--port", help="OpenCR serial port (default first /dev/ttyACM*)")
    ap.add_argument("--bus", choices=["auto", "opencr", "dxl"], default="auto")
    ap.add_argument("--baud", type=int, default=lf.MOTOR_BAUD, help="motor bus speed for --bus dxl")
    ap.add_argument("--udp-port", type=int, default=5555)
    ap.add_argument("--pair", type=Path, default=lf.PAIR_PATH)
    a = ap.parse_args()

    lq = leader_pose(a.udp_port)
    arm = lf.connect(a.port, a.bus, a.baud)
    off = lf.ROBOT_OFFSETS[a.robot]
    fq = lf.ticks_to_q(arm.present_ticks(), off)
    pair = lf.load_pair(a.pair)
    np.set_printoptions(precision=3, suppress=True)
    print("leader  ", lq[:4])
    print("follower", fq[:4])
    if a.action == "calibrate":
        pair = fq[:4] - lq[:4]
        lo, hi = lf.save_pair(pair, a.pair, a.robot, a.leader_robot)
        print("saved   ", pair, "->", a.pair)
        print("range from leader (follower joints)  lower", lo, " upper", hi)
    elif a.action == "match":
        if pair is None:
            sys.exit(f"no saved pair in {a.pair}: put both arms in the same pose and run calibrate first")
        limits = lf.load_pair_limits(a.pair) or lf.ROBOT_LIMITS[a.robot]
        goal = lf.move_to(arm, off, lq[:4] + pair, limits)
        print("moving to", goal[:4], "(torque on; relaxarm to release)")
    else:
        print("pair    ", pair, f"({a.pair})" if pair is not None else "(none saved)")
        lim = lf.load_pair_limits(a.pair)
        if lim is not None:
            print("range from leader  lower", lim[0], " upper", lim[1])


if __name__ == "__main__":
    main()
