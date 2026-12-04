#!/usr/bin/env python3
"""스캔에서 잘라낸 수거함 GLB를 한 가지 색으로 칠한 정적 충돌 USD로 바꾼다.
바닥 중심이 원점, 바닥면 z=0. 색은 밝은 표면 텍스처의 평균(스캔 구멍·얼룩을 덮는다)."""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ap = argparse.ArgumentParser()
ap.add_argument('glb', type=Path)
ap.add_argument('out', type=Path)
a = ap.parse_args()

m = trimesh.load(a.glb).to_geometry()
v = m.vertices
v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)  # glTF Y-up -> Z-up
tex = np.asarray(m.visual.material.baseColorTexture)[..., :3]
th, tw = tex.shape[:2]
uv = m.visual.uv
col = tex[np.clip(((1 - uv[:, 1]) * th).astype(int), 0, th - 1), np.clip((uv[:, 0] * tw).astype(int), 0, tw - 1)]
bright = col.min(1) > 150
color = (col[bright].mean(0) / 255).round(3)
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
mesh.CreateDoubleSidedAttr(True)
UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')
mat = UsdShade.Material.Define(st, '/Bin/Look')
sh = UsdShade.Shader.Define(st, '/Bin/Look/Shader')
sh.CreateIdAttr('UsdPreviewSurface')
sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*color))
sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.6)
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
st.GetRootLayer().Save()
print(a.out, 'size', (hi - lo).round(3), 'color', color)
