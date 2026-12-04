#!/usr/bin/env python3
"""Scaniverse GLB 메시 → Isaac용 USDA(텍스처 + 정적 삼각형 메시 충돌체) + Nav2 2D 맵.

필요: trimesh, numpy, pillow, usd-core(pxr).
GLB는 Y-up·m 단위다. Z-up으로 돌리고, 바닥 높이를 z=0에, 울타리 안쪽 중심을 xy 원점에 둔다.
2D 맵은 바닥 위 [--zmin, --zmax] 높이의 면을 장애물로 찍는다.
"""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('glb', type=Path)
    ap.add_argument('--out', type=Path, default=ROOT / 'sim/assets/arena_scan')
    ap.add_argument('--map', type=Path, default=ROOT / 'maps/arena_scan')
    ap.add_argument('--resolution', type=float, default=0.05)
    ap.add_argument('--zmin', type=float, default=0.05)
    ap.add_argument('--zmax', type=float, default=0.50)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)

    m = trimesh.load(a.glb).to_geometry()
    v = m.vertices.copy()
    v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)  # Y-up → Z-up
    floor = np.percentile(v[:, 2], 10)
    v[:, 2] -= floor
    # 바닥 면(높이 0 근처)이 가장 빽빽한 영역 = 울타리 안쪽. 그 중앙값을 원점으로.
    low = v[np.abs(v[:, 2]) < 0.02]
    v[:, :2] -= np.median(low[:, :2], 0)

    tex = m.visual.material.baseColorTexture if hasattr(m.visual.material, 'baseColorTexture') else m.visual.material.image
    Image.fromarray(np.asarray(tex)[..., :3]).save(a.out / 'texture.jpg', quality=90)
    uv = m.visual.uv

    stage = Usd.Stage.CreateNew(str(a.out / 'arena_scan.usdc'))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/ArenaScan')
    stage.SetDefaultPrim(root.GetPrim())
    mesh = UsdGeom.Mesh.Define(stage, '/ArenaScan/Mesh')
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * len(m.faces)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(m.faces.reshape(-1).astype(np.int32)))
    mesh.CreateSubdivisionSchemeAttr('none')
    mesh.CreateDoubleSidedAttr(True)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32)))
    UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr('none')

    mat = UsdShade.Material.Define(stage, '/ArenaScan/Looks/Scan')
    sh = UsdShade.Shader.Define(stage, '/ArenaScan/Looks/Scan/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.9)
    rd = UsdShade.Shader.Define(stage, '/ArenaScan/Looks/Scan/st')
    rd.CreateIdAttr('UsdPrimvarReader_float2')
    rd.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tx = UsdShade.Shader.Define(stage, '/ArenaScan/Looks/Scan/Tex')
    tx.CreateIdAttr('UsdUVTexture')
    tx.CreateInput('file', Sdf.ValueTypeNames.Asset).Set('./texture.jpg')
    tx.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(rd.ConnectableAPI(), 'result')
    tx.CreateInput('wrapS', Sdf.ValueTypeNames.Token).Set('clamp')
    tx.CreateInput('wrapT', Sdf.ValueTypeNames.Token).Set('clamp')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(
        tx.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()

    # 2D 맵: 장애물 높이대의 삼각형을 표본점으로 찍는다
    tri = v[m.faces]
    pts, _ = trimesh.sample.sample_surface_even(trimesh.Trimesh(v, m.faces, process=False), 400000)
    obs = pts[(pts[:, 2] > a.zmin) & (pts[:, 2] < a.zmax)]
    lo = v[:, :2].min(0) - 0.1
    hi = v[:, :2].max(0) + 0.1
    W, H = np.ceil((hi - lo) / a.resolution).astype(int)
    img = np.full((H, W), 205, np.uint8)  # 모름
    seen = pts[np.abs(pts[:, 2]) < 0.03][:, :2]
    ij = ((seen - lo) / a.resolution).astype(int)
    img[ij[:, 1], ij[:, 0]] = 254  # 바닥이 보인 칸 = 빈 곳
    ij = ((obs[:, :2] - lo) / a.resolution).astype(int)
    img[ij[:, 1], ij[:, 0]] = 0
    img = img[::-1]
    a.map.with_suffix('.pgm').write_bytes(f'P5\n{W} {H}\n255\n'.encode() + img.tobytes())
    a.map.with_suffix('.yaml').write_text(
        f'image: {a.map.name}.pgm\nmode: trinary\nresolution: {a.resolution:.3f}\n'
        f'origin: [{lo[0]:.3f}, {lo[1]:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print('extent', v.min(0).round(2), v.max(0).round(2), 'map', W, H, 'tri', len(tri))


if __name__ == '__main__':
    main()
