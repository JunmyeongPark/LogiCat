"""Copy the OpenCR 1.5.3 Waffle library and prepare a 3 Mbps build with torque off at startup."""

import argparse
from pathlib import Path
import shutil

EDITS = {
    "turtlebot3_motor_driver.cpp": (
        ("DXL_PORT_BAUDRATE = 1000000", "DXL_PORT_BAUDRATE = 3000000"),
        ("set_torque(true);", "set_torque(false);"),
    ),
    "open_manipulator_driver.cpp": (("set_torque(true);", "set_torque(false);"),),
    "turtlebot3.cpp": (
        ("motor_driver.set_torque(true);", "motor_driver.set_torque(false);"),
        ("manipulator_driver.set_torque(true);", "manipulator_driver.set_torque(false);"),
    ),
}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="Installed turtlebot3_ros2 library")
    parser.add_argument("destination", type=Path, help="New library directory")
    args = parser.parse_args()
    sources = Path("src/turtlebot3")
    updates = {}
    for name, edits in EDITS.items():
        path = sources / name
        contents = (args.source / path).read_bytes()
        for before, after in edits:
            if contents.count(before.encode()) != 1:
                parser.error(f"Unexpected source version at {path}: {before}")
            contents = contents.replace(before.encode(), after.encode(), 1)
        updates[path] = contents
    shutil.copytree(args.source, args.destination)
    for path, contents in updates.items():
        (args.destination / path).write_bytes(contents)


if __name__ == "__main__":
    main()
