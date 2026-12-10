"""config/control.yaml lists every module parameter with its default; core constants match logicat_interfaces."""
import dataclasses
import os

import pytest
import yaml

from logicat_control import arm_controller as A
from logicat_control import core as C

YAML = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', 'config', 'control.yaml')


def test_yaml_matches_dataclass_defaults():
    with open(YAML) as f:
        params = yaml.safe_load(f)['control_master']['ros__parameters']
    p = C.Params()
    for section in ('core', 'lateral', 'longitudinal', 'goal', 'progress', 'arm', 'gripper'):
        obj = getattr(p, section)
        names = {f.name for f in dataclasses.fields(obj)} - {'map_frame'}    # map_frame comes from frames.map
        assert set(params[section]) == names, section
        for n in names:
            assert params[section][n] == pytest.approx(getattr(obj, n)) if not isinstance(getattr(obj, n), str) \
                else params[section][n] == getattr(obj, n), f'{section}.{n}'


def test_constants_match_messages():
    msg = pytest.importorskip('logicat_interfaces.msg')
    tg, ts, ag, st, fc = msg.TrackGoal, msg.TrackStatus, msg.ArmGoal, msg.ArmStatus, msg.FaultCode
    assert (C.NORMAL, C.REVERSE, C.STRAIGHT, C.SPIN, C.STOP) == (tg.NORMAL, tg.REVERSE, tg.STRAIGHT, tg.SPIN, tg.STOP)
    for s in (ts, st):
        assert (C.RUNNING, C.SUCCEEDED, C.FAILED, C.CANCELED) == (s.RUNNING, s.SUCCEEDED, s.FAILED, s.CANCELED)
    assert (C.MODE_NONE, C.MODE_NORMAL, C.MODE_APPROACH, C.MODE_REVERSE, C.MODE_STRAIGHT, C.MODE_SPIN) == \
        (ts.MODE_NONE, ts.MODE_NORMAL, ts.MODE_APPROACH, ts.MODE_REVERSE, ts.MODE_STRAIGHT, ts.MODE_SPIN)
    assert (C.ERROR_NONE, C.ERROR_UNKNOWN, C.ERROR_TF, C.ERROR_INVALID_PATH, C.ERROR_NO_PROGRESS, C.ERROR_OFF_PATH,
            C.ERROR_TIMEOUT) == (ts.ERROR_NONE, ts.ERROR_UNKNOWN, ts.ERROR_TF, ts.ERROR_INVALID_PATH,
                                 ts.ERROR_NO_PROGRESS, ts.ERROR_OFF_PATH, ts.ERROR_TIMEOUT)
    assert (A.POSE, A.PICK, A.PLACE, A.GRIP, A.STOP) == (ag.POSE, ag.PICK, ag.PLACE, ag.GRIP, ag.STOP)
    assert (A.F20_CANNOT_GRASP, A.F21_GRASP_MISSED, A.F22_DROPPED, A.F30_CANNOT_PLACE, A.F90_MODULE_ERROR) == \
        (fc.F20_CANNOT_GRASP, fc.F21_GRASP_MISSED, fc.F22_DROPPED, fc.F30_CANNOT_PLACE, fc.F90_MODULE_ERROR)
