#!/usr/bin/env python3
"""사진으로 Isaac 소품 USD를 만든다: 말차에몽·초코에몽 종이팩, 220 mL 플라스틱 병.

- 종이팩: IMG_3400~3405(앞·옆·뒤·옆·위·아래) 사진에서 면을 잘라 한 장의 아틀라스에 붙여 상자에 입힌다.
  크기는 앞면(h/w 2.31)·옆면(3.1)·윗면(1.39) 비율과 190 mL 부피로 정한 50x37x115 mm.
  초코에몽은 사진이 없어 말차 아틀라스의 초록을 갈색으로 바꾼 임시본이다(사진이 오면 교체).
- 병: IMG_3396 줄자 기준 전체 높이 178 mm. 회전체 단면으로 몸통(투명 PET)·라벨·빨간 뚜껑·투명 스포츠캡을 만든다.
필요: numpy, pillow, usd-core.
"""
import argparse
import colorsys
from pathlib import Path

import numpy as np
from PIL import Image, ImageOps
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parent.parent
W, D, H = 0.050, 0.037, 0.115  # 종이팩 (x 앞면 폭, y 옆면 폭, z 높이)

# 원본 해상도(3024x4032, EXIF 회전 후) 기준 자르기 상자 (x0, y0, x1, y1)
CARTON_CROPS = {
    'front': ('IMG_3400.jpg', (892, 824, 1848, 3032), 0),
    'right': ('IMG_3401.jpg', (1000, 600, 1896, 3360), 0),
    'back': ('IMG_3402.jpg', (772, 584, 1948, 3320), 0),
    'left': ('IMG_3403.jpg', (960, 800, 1816, 3680), 0),
    'top': ('IMG_3404.jpg', (912, 1640, 1992, 3240), 90),
    'bottom': ('IMG_3405.jpg', (968, 1320, 1968, 2720), 90),
}
LABEL_CROP = ('IMG_3396.jpg', (570, 2880, 1830, 4032))


def photo(src, name, box, rot=0):
    im = ImageOps.exif_transpose(Image.open(src / name)).convert('RGB').crop(box)
    return im.rotate(rot, expand=True) if rot else im


def carton_atlas(src):
    """4x2 칸 아틀라스(칸당 512x1024): 앞 오른 뒤 왼 / 위 아래."""
    cell = (512, 1024)
    atlas = Image.new('RGB', (cell[0] * 4, cell[1] * 2), (200, 200, 200))
    for k, face in enumerate(['front', 'right', 'back', 'left', 'top', 'bottom']):
        name, box, rot = CARTON_CROPS[face]
        atlas.paste(photo(src, name, box, rot).resize(cell, Image.LANCZOS), ((k % 4) * cell[0], (k // 4) * cell[1]))
    return atlas


def to_choco(atlas):
    a = np.asarray(atlas).astype(float) / 255
    hsv = np.array([colorsys.rgb_to_hsv(*p) for p in a.reshape(-1, 3)])
    green = (hsv[:, 0] > 0.15) & (hsv[:, 0] < 0.40) & (hsv[:, 1] > 0.25)
    hsv[green, 0] = 0.07  # 갈색
    hsv[green, 2] *= 0.6
    rgb = np.array([colorsys.hsv_to_rgb(*p) for p in hsv]).reshape(a.shape)
    return Image.fromarray((rgb * 255).astype(np.uint8))


def material(stage, path, rgb=None, tex=None, rough=0.6, opacity=1.0, metal=0.0):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, f'{path}/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(rough)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metal)
    sh.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
    if tex:
        st = UsdShade.Shader.Define(stage, f'{path}/St')
        st.CreateIdAttr('UsdPrimvarReader_float2')
        st.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tx = UsdShade.Shader.Define(stage, f'{path}/Tex')
        tx.CreateIdAttr('UsdUVTexture')
        tx.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex)
        tx.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), 'result')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(
            tx.CreateOutput('rgb', Sdf.ValueTypeNames.Float3))
    else:
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat


def new_stage(path, root):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    r = UsdGeom.Xform.Define(stage, f'/{root}')
    stage.SetDefaultPrim(r.GetPrim())
    UsdPhysics.RigidBodyAPI.Apply(r.GetPrim())
    return stage, r


def mesh(stage, path, pts, faces, uvs=None, mat=None):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
    m.CreateFaceVertexCountsAttr(Vt.IntArray([len(f) for f in faces]))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray([i for f in faces for i in f]))
    m.CreateSubdivisionSchemeAttr('none')
    if uvs is not None:
        UsdGeom.PrimvarsAPI(m).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                             UsdGeom.Tokens.faceVarying).Set(Vt.Vec2fArray([Gf.Vec2f(*u) for u in uvs]))
    if mat:
        UsdShade.MaterialBindingAPI.Apply(m.GetPrim()).Bind(mat)
    return m


def build_carton(out, name, atlas):
    out.mkdir(parents=True, exist_ok=True)
    atlas.save(out / 'atlas.jpg', quality=92)
    stage, root = new_stage(out / f'{name}.usda', 'Carton')
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(0.205)
    x, y = W / 2, D / 2
    P = [(-x, -y, 0), (x, -y, 0), (x, y, 0), (-x, y, 0), (-x, -y, H), (x, -y, H), (x, y, H), (-x, y, H)]

    def cell(c, r):  # 칸 (c, r)의 UV 사각형: 좌하, 우하, 우상, 좌상
        u0, u1 = c / 4, (c + 1) / 4
        v1, v0 = 1 - r / 2, 1 - (r + 1) / 2
        return [(u0, v0), (u1, v0), (u1, v1), (u0, v1)]
    faces = [([0, 1, 5, 4], cell(0, 0)),   # 앞(-y)
             ([1, 2, 6, 5], cell(1, 0)),   # 오른(+x)
             ([2, 3, 7, 6], cell(2, 0)),   # 뒤(+y)
             ([3, 0, 4, 7], cell(3, 0)),   # 왼(-x)
             ([4, 5, 6, 7], cell(0, 1)),   # 위
             ([3, 2, 1, 0], cell(1, 1))]   # 아래
    mat = material(stage, '/Carton/Looks/Print', tex='./atlas.jpg', rough=0.5)
    mesh(stage, '/Carton/Visual', P, [f for f, _ in faces], [u for _, u in faces for u in u], mat)
    col = UsdGeom.Cube.Define(stage, '/Carton/Collision')
    col.CreateSizeAttr(1.0)
    col.AddTranslateOp().Set(Gf.Vec3d(0, 0, H / 2))
    col.AddScaleOp().Set(Gf.Vec3f(W, D, H))
    col.CreatePurposeAttr('guide')
    UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    stage.GetRootLayer().Save()


def revolve(profile, n=48, v_range=None):
    """profile: [(z, r)] → 측면 메시. v_range=(z0, z1)이면 그 높이를 v 0..1로 둘러 감는 UV."""
    pts, faces, uvs = [], [], []
    for z, r in profile:
        for k in range(n + 1):
            t = 2 * np.pi * k / n
            pts.append((r * np.cos(t), r * np.sin(t), z))
    for i in range(len(profile) - 1):
        for k in range(n):
            a, b = i * (n + 1) + k, (i + 1) * (n + 1) + k
            faces.append([a, a + 1, b + 1, b])
            if v_range:
                z0, z1 = v_range
                va = (profile[i][0] - z0) / (z1 - z0)
                vb = (profile[i + 1][0] - z0) / (z1 - z0)
                uvs += [(k / n, va), ((k + 1) / n, va), ((k + 1) / n, vb), (k / n, vb)]
    return pts, faces, (uvs if v_range else None)


def disk(z, r, n=48, up=True):
    pts = [(0, 0, z)] + [(r * np.cos(2 * np.pi * k / n), r * np.sin(2 * np.pi * k / n), z) for k in range(n)]
    faces = [[0, 1 + k, 1 + (k + 1) % n] if up else [0, 1 + (k + 1) % n, 1 + k] for k in range(n)]
    return pts, faces


def build_bottle(out, src):
    out.mkdir(parents=True, exist_ok=True)
    photo(src, *LABEL_CROP).resize((1024, 320), Image.LANCZOS).save(out / 'label.jpg', quality=92)
    stage, root = new_stage(out / 'pet_bottle.usda', 'Bottle')
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(0.245)
    R = 0.028
    body = [(0.0, R - 0.003), (0.004, R), (0.100, R), (0.112, R - 0.004), (0.124, 0.019), (0.130, 0.0135)]
    clear = material(stage, '/Bottle/Looks/PET', rgb=(0.85, 0.93, 0.97), rough=0.05, opacity=0.35)
    lab = material(stage, '/Bottle/Looks/Label', tex='./label.jpg', rough=0.4)
    red = material(stage, '/Bottle/Looks/Cap', rgb=(0.85, 0.08, 0.08), rough=0.35)
    white = material(stage, '/Bottle/Looks/Ring', rgb=(0.95, 0.95, 0.95), rough=0.4)
    p, f, _ = revolve(body)
    mesh(stage, '/Bottle/Body', p, f, mat=clear)
    p, f = disk(0.0, R - 0.003, up=False)
    mesh(stage, '/Bottle/Base', p, f, mat=clear)
    p, f, uv = revolve([(0.020, R + 0.0005), (0.098, R + 0.0005)], v_range=(0.020, 0.098))
    mesh(stage, '/Bottle/Label', p, f, uv, lab)
    for name, prof, mat in [
        ('NeckRing', [(0.130, 0.017), (0.133, 0.017)], white),
        ('Cap', [(0.133, 0.0155), (0.160, 0.0155)], red),
        ('SportCap', [(0.160, 0.011), (0.178, 0.011)], clear),
    ]:
        p, f, _ = revolve(prof)
        mesh(stage, f'/Bottle/{name}', p, f, mat=mat)
        p, f = disk(prof[-1][0], prof[-1][1])
        mesh(stage, f'/Bottle/{name}Top', p, f, mat=mat)
    col = UsdGeom.Cylinder.Define(stage, '/Bottle/Collision')
    col.CreateRadiusAttr(R)
    col.CreateHeightAttr(0.178)
    col.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.089))
    col.CreatePurposeAttr('guide')
    UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    stage.GetRootLayer().Save()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--photos', type=Path, default=Path.home() / 'Downloads')
    ap.add_argument('--out', type=Path, default=ROOT / 'sim/assets/props')
    a = ap.parse_args()
    atlas = carton_atlas(a.photos)
    build_carton(a.out / 'matcha_emong', 'matcha_emong', atlas)
    build_carton(a.out / 'choco_emong', 'choco_emong', to_choco(atlas))
    build_bottle(a.out / 'pet_bottle', a.photos)
    print('ok', a.out)


if __name__ == '__main__':
    main()
