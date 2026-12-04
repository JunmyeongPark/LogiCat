from pathlib import Path
import sys

import pytest

pytest.importorskip("serial")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "teleop_dataset"))

from configure_opencr_teleop import AXIS_FIELDS, configure, encode_config


def settings():
    axis = dict(zip(AXIS_FIELDS, (-1, 1, .1, .2, .01, 0, 0, .56, 40, 1, 2048, 1)))
    return {
        "role": "follower", "goal_timeout_ms": 100,
        "gripper": {"open_tick": 1586, "closed_tick": 3223, "current_raw": 60},
        "axes": [axis.copy() for _ in range(4)],
    }


class SerialStub:
    def __init__(self, replies):
        self.replies = iter(replies)
        self.writes = []

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.writes.append(data)

    def readline(self, _):
        return next(self.replies)


def test_configures_all_axes_without_enabling_torque():
    commands = encode_config(settings())
    port = SerialStub(
        [b"status,enabled=0\n", *(reply + b"\n" for _, reply in commands),
         b"status,role=follower,enabled=0\n"],
    )
    assert configure(port, commands) == "status,role=follower,enabled=0"
    assert port.writes == [b"t", *(data for data, _ in commands), b"t"]
    assert port.writes[-2] == b"p2,100,1586,3223,60\n"


def test_enabled_firmware_receives_no_configuration():
    port = SerialStub([b"status,enabled=1\n"])
    with pytest.raises(ValueError, match="disabled"):
        configure(port, encode_config(settings()))
    assert port.writes == [b"t"]


def test_calibration_must_be_valid_before_any_serial_write():
    config = settings()
    config["axes"][2]["current_limit_raw"] = 1.5
    with pytest.raises(ValueError, match="Axis 3"):
        encode_config(config)
