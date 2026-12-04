"""Load calibrated role and axis settings into a disabled OpenCR over USB."""

import argparse
import json
import math
from pathlib import Path

import serial


AXIS_FIELDS = (
    "lower", "upper", "margin", "kp", "kd", "coulomb", "viscous",
    "ampere_per_nm", "current_limit_raw", "gravity_scale", "zero_tick", "sign",
)


def encode_config(config):
    role = {"leader": 1, "follower": 2}[config["role"]]
    timeout = config["goal_timeout_ms"]
    if type(timeout) is not int or not 10 <= timeout <= 1000:
        raise ValueError("goal_timeout_ms must be an integer from 10 to 1000")

    grip = config.get("gripper", {}) if role == 2 else {}
    opened, closed, current = (grip.get(name, 0) for name in ("open_tick", "closed_tick", "current_raw"))
    if role == 2 and (
        any(type(value) is not int for value in (opened, closed, current))
        or not all(0 <= tick < 4096 for tick in (opened, closed))
        or not 0 < abs(closed - opened) < 2048
        or not 1 <= current <= 2000
    ):
        raise ValueError("Follower requires valid gripper endpoints and a positive current limit")

    axes = config["axes"]
    if len(axes) != 4:
        raise ValueError("Exactly four calibrated axes are required")
    commands = []
    for index, axis in enumerate(axes):
        values = [axis[field] for field in AXIS_FIELDS]
        lower, upper, margin, kp, kd, coulomb, viscous, gain, limit, scale, zero, sign = values
        if any(type(value) not in (int, float) or not math.isfinite(value) for value in values):
            raise ValueError(f"Axis {index + 1}: data must be finite numbers")
        if (
            not -math.pi < lower < upper < math.pi or not 0 <= margin < (upper - lower) / 2
            or min(kp, kd, coulomb, viscous) < 0 or not 0 <= scale <= 1.5 or gain <= 0
            or type(limit) is not int or not 1 <= limit <= 2000
            or type(zero) is not int or not 0 <= zero < 4096
            or type(sign) is not int or sign not in (-1, 1)
        ):
            raise ValueError(f"Axis {index + 1}: invalid limits, gains or calibration")
        fields = ",".join(format(value, ".9g") for value in values)
        encoded = f"a{index},{fields}\n".encode("ascii")
        if len(encoded) > 160:
            raise ValueError(f"Axis {index + 1}: calibration exceeds firmware line length")
        commands.append((encoded, f"axis_ack,{index}".encode("ascii")))
    commands.append((f"p{role},{timeout},{opened},{closed},{current}\n".encode("ascii"), b"role_ack"))
    return commands


def configure(port, commands):
    port.reset_input_buffer()
    port.write(b"t")
    status = port.readline(512).strip()
    if not status.startswith(b"status,") or b"enabled=0" not in status.split(b","):
        raise ValueError(f"OpenCR must report disabled before configuring: {status!r}")
    for command, expected in commands:
        port.write(command)
        answer = port.readline(512).strip()
        if answer != expected:
            raise ValueError(f"Expected {expected!r}, received {answer!r}; repeat full configuration")
    port.write(b"t")
    status = port.readline(512).strip()
    if not status.startswith(b"status,") or b"enabled=0" not in status.split(b","):
        raise ValueError(f"Could not confirm disabled state after configuration: {status!r}")
    return status.decode("ascii")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--config", type=Path, required=True, help="Calibrated role and four axes in JSON")
    args = parser.parse_args()
    try:
        commands = encode_config(json.loads(args.config.read_text()))
        with serial.Serial(args.port, 115200, timeout=2, write_timeout=2, exclusive=True) as port:
            print(configure(port, commands))
    except (KeyError, TypeError, ValueError, OSError) as error:
        parser.exit(1, f"{error}\n")


if __name__ == "__main__":
    main()
