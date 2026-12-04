#!/usr/bin/env python3
"""수거함 STL(mm, 윗면·-y 면이 열린 속 빈 상자)을 흰 PLA 정적 충돌 USD로 바꾼다.
-90° 돌려 입구가 -x(도면의 서쪽)를 보게 하고, 바닥 중심을 원점·바닥면을 z=0에 둔다."""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ap = argparse.ArgumentParser()
ap.add_argument('stl', type=Path)
ap.add_argument('out', type=Path)
a = ap.parse_args()

m = trimesh.load(a.stl)
v = m.vertices * 0.001
v = np.stack([v[:, 1], -v[:, 0], v[:, 2]], 1)  # z축 -90°: -y 입구 -> -x
lo, hi = v.min(0), v.max(0)
v -= [(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, lo[2]]

st = Usd.Stage.CreateNew(str(a.out))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
root = UsdGeom.Xform.Define(st, '/Bin')
st.SetDefaultPrim(root.GetPrim())
mesh = UsdGeom.Mesh.Define(st, '/Bin/Mesh')
mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
mesh.CreateFaceVertexCountsAttr([3] * len(m.faces))
mesh.CreateFaceVertexIndicesAttr(m.faces.reshape(-1).tolist())
mesh.CreateSubdivisionSchemeAttr('none')
UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
mat = UsdShade.Material.Define(st, '/Bin/Look')
sh = UsdShade.Shader.Define(st, '/Bin/Look/Shader')
sh.CreateIdAttr('UsdPreviewSurface')
sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.92, 0.92, 0.90))  # 흰 PLA
sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.45)
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
st.GetRootLayer().Save()
print(a.out, 'size', (hi - lo).round(3))
