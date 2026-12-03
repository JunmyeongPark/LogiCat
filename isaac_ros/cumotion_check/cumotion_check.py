"""Collision check of arm joint configurations (joint1..4, rad) with the cuMotion sphere model and the floor box.

    from cumotion_check import CollisionChecker
    cc = CollisionChecker()                    # model from ~/.cache/logicat/planner (isaac_ros/prepare_planner.py)
    r = cc.check(chunk[:, :4])                 # dict of arrays: self, floor, floor_dist (m, negative = penetrating)

Needs libcumotion_check.so (./build.sh). The gripper is fixed at the model's aperture (0.01 m), so gripper motion in
the chunk is not checked. shortcut: floor numbers duplicated from tools/add_floor.py (a test keeps them equal).
"""
import ctypes
from pathlib import Path

import numpy as np

FLOOR = dict(x0=0.13, x1=0.83, half_w=0.6, thick=0.02)  # = tools/add_floor.py X0, X1, HALF_W, THICK
MODEL = Path.home() / ".cache/logicat/planner"
_D = ctypes.POINTER(ctypes.c_double)
_I = ctypes.POINTER(ctypes.c_int)


class CollisionChecker:
    def __init__(self, model_dir=MODEL):
        lib = ctypes.CDLL(str(Path(__file__).resolve().parent / "libcumotion_check.so"))
        lib.cc_create.restype = ctypes.c_void_p
        lib.cc_create.argtypes = [ctypes.c_char_p, ctypes.c_char_p] + [ctypes.c_double] * 4
        lib.cc_joint_names.restype = ctypes.c_char_p
        lib.cc_joint_names.argtypes = [ctypes.c_void_p]
        lib.cc_check.argtypes = [ctypes.c_void_p, _D, ctypes.c_int, _I, _I, _D]
        lib.cc_destroy.argtypes = [ctypes.c_void_p]
        lib.cc_num_spheres.argtypes = [ctypes.c_void_p]
        lib.cc_sphere_frame.restype = ctypes.c_char_p
        lib.cc_sphere_frame.argtypes = [ctypes.c_void_p, ctypes.c_int]
        lib.cc_spheres.argtypes = [ctypes.c_void_p, _D, _D, _D]
        xrdf, urdf = Path(model_dir) / "arm.xrdf", Path(model_dir) / "arm.urdf"
        for f in (xrdf, urdf):
            if not f.is_file():
                raise FileNotFoundError(f"{f}: run isaac_ros/prepare_planner.py (docs/vla-control/2026-12-03-cumotion)")
        self._lib = lib
        self._h = lib.cc_create(str(xrdf).encode(), str(urdf).encode(), *FLOOR.values())
        self.joint_names = lib.cc_joint_names(self._h).decode().split(",")
        assert self.joint_names == ["joint1", "joint2", "joint3", "joint4"], self.joint_names

    def check(self, q):
        q = np.ascontiguousarray(np.atleast_2d(q), dtype=np.float64)
        assert q.shape[1] == 4, q.shape
        n = len(q)
        s, w, d = np.zeros(n, np.int32), np.zeros(n, np.int32), np.zeros(n)
        self._lib.cc_check(self._h, q.ctypes.data_as(_D), n, s.ctypes.data_as(_I), w.ctypes.data_as(_I),
                           d.ctypes.data_as(_D))
        return {"self": s.astype(bool), "floor": w.astype(bool), "floor_dist": d}

    def spheres(self, q):
        """(frame names, centers n x 3 in the base frame, radii n) for one configuration, for visualization."""
        n = self._lib.cc_num_spheres(self._h)
        q = np.ascontiguousarray(q, dtype=np.float64)
        xyz, r = np.zeros((n, 3)), np.zeros(n)
        self._lib.cc_spheres(self._h, q.ctypes.data_as(_D), xyz.ctypes.data_as(_D), r.ctypes.data_as(_D))
        return [self._lib.cc_sphere_frame(self._h, i).decode() for i in range(n)], xyz, r

    def __del__(self):
        if getattr(self, "_h", None):
            self._lib.cc_destroy(self._h)
