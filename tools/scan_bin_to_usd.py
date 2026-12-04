#!/usr/bin/env python3
"""스캔에서 잘라낸 수거함 GLB의 크기·색을 재서, 흰 PLA 수거함(정적 충돌) USD로 다시 그린다.
윗면과 서쪽(-x, 입구) 면이 없는 속 빈 직육면체. 바닥 중심이 원점, 바닥면 z=0."""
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

st = Usd.Stage.CreateNew(str(a.out))
UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(st, 1.0)
root = UsdGeom.Xform.Define(st, '/Bin')
st.SetDefaultPrim(root.GetPrim())
sx, sy, sz = (hi - lo).tolist()
t = 0.004  # 벽 두께
parts = []
for name, c, size in [('Bottom', (0, 0, t / 2), (sx, sy, t)),
                      ('East', (sx / 2 - t / 2, 0, sz / 2), (t, sy, sz)),
                      ('North', (0, sy / 2 - t / 2, sz / 2), (sx, t, sz)), ('South', (0, -sy / 2 + t / 2, sz / 2), (sx, t, sz))]:
    cube = UsdGeom.Cube.Define(st, f'/Bin/{name}')
    cube.CreateSizeAttr(1.0)
    x = UsdGeom.XformCommonAPI(cube)
    x.SetTranslate(Gf.Vec3d(*c))
    x.SetScale(Gf.Vec3f(*size))
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    parts.append(cube.GetPrim())
mat = UsdShade.Material.Define(st, '/Bin/Look')
sh = UsdShade.Shader.Define(st, '/Bin/Look/Shader')
sh.CreateIdAttr('UsdPreviewSurface')
sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0.92, 0.92, 0.90))  # 흰 PLA
sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.45)
mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
for q in parts:
    UsdShade.MaterialBindingAPI.Apply(q).Bind(mat)
st.GetRootLayer().Save()
print(a.out, 'size', (hi - lo).round(3), 'color', color)
