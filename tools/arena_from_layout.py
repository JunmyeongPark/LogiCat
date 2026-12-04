#!/usr/bin/env python3
"""sim/assets/arena/layout.yaml → Isaac용 arena.usda + Nav2용 2D 맵(maps/arena.pgm/.yaml).

pxr 없이 USDA 텍스트를 직접 쓴다. 벽·기둥·트레이는 정적 충돌체, 상자는 강체.
"""
import argparse
import math
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent

MATERIALS = {
    'Carpet': (0.58, 0.57, 0.54, 0.95),
    'Panel': (0.30, 0.33, 0.42, 1.0),
    'Post': (0.10, 0.25, 0.85, 0.4),
    'Tray': (0.93, 0.93, 0.92, 0.5),
    'Cardboard': (0.72, 0.55, 0.36, 0.85),
}
OPACITY = {'Panel': 0.45}  # 칸막이는 비치는 망사 천: ior 1·거칠기 1로 유리처럼 반사·굴절하지 않게


def material_block():
    out = ['def Scope "Looks"\n{']
    for name, (r, g, b, rough) in MATERIALS.items():
        out.append(f'''    def Material "{name}"
    {{
        token outputs:surface.connect = </Arena/Looks/{name}/Shader.outputs:surface>
        def Shader "Shader"
        {{
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = ({r}, {g}, {b})
            float inputs:roughness = {rough}
            float inputs:opacity = {OPACITY.get(name, 1.0)}
            float inputs:ior = {1.0 if name in OPACITY else 1.5}
            token outputs:surface
        }}
    }}''')
    out.append('}')
    return '\n'.join(out)


def cube(name, center, size, yaw_deg, mat, collide=True, indent='    '):
    schemas = '"MaterialBindingAPI", "PhysicsCollisionAPI"' if collide else '"MaterialBindingAPI"'
    sx, sy, sz = size
    return f'''{indent}def Cube "{name}" (prepend apiSchemas = [{schemas}])
{indent}{{
{indent}    double size = 1
{indent}    rel material:binding = </Arena/Looks/{mat}>
{indent}    double3 xformOp:translate = ({center[0]:.4f}, {center[1]:.4f}, {center[2]:.4f})
{indent}    float3 xformOp:rotateXYZ = (0, 0, {yaw_deg:.2f})
{indent}    float3 xformOp:scale = ({sx:.4f}, {sy:.4f}, {sz:.4f})
{indent}    uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ", "xformOp:scale"]
{indent}}}'''


def cylinder(name, x, y, r, h, mat, i='        '):
    return f'''{i}def Cylinder "{name}" (prepend apiSchemas = ["MaterialBindingAPI", "PhysicsCollisionAPI"])
{i}{{
{i}    uniform token axis = "Z"
{i}    double radius = {r}
{i}    double height = {h}
{i}    rel material:binding = </Arena/Looks/{mat}>
{i}    double3 xformOp:translate = ({x:.4f}, {y:.4f}, {h / 2:.4f})
{i}    uniform token[] xformOpOrder = ["xformOp:translate"]
{i}}}'''


def segments(L):
    walls = L['walls']['outer'] + L['walls']['inner']
    return [(np.array(a, float), np.array(b, float)) for a, b in walls]


def build_usda(L):
    p = L['panel']
    parts = ['#usda 1.0\n(\n    defaultPrim = "Arena"\n    metersPerUnit = 1\n    upAxis = "Z"\n)\n',
             'def Xform "Arena"\n{', material_block()]
    xs = [c[0] for s in segments(L) for c in s]
    ys = [c[1] for s in segments(L) for c in s]
    w, d = max(xs) - min(xs) + 2, max(ys) - min(ys) + 2
    parts.append(cube('Floor', ((max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2, -0.01),
                      (w, d, 0.02), 0, 'Carpet'))
    ft = L.get('floor_texture')
    if ft:  # 스캔에서 구운 바닥 사진을 위에 얇게 덮는다(충돌은 아래 Floor 상자가 맡음)
        (x0, y0), (x1, y1) = ft['min'], ft['max']
        parts.append(f'''    def Mesh "FloorPhoto" (prepend apiSchemas = ["MaterialBindingAPI"])
    {{
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0, 1, 2, 3]
        point3f[] points = [({x0}, {y0}, 0.001), ({x1}, {y0}, 0.001), ({x1}, {y1}, 0.001), ({x0}, {y1}, 0.001)]
        texCoord2f[] primvars:st = [(0, 0), (1, 0), (1, 1), (0, 1)] (interpolation = "vertex")
        uniform token subdivisionScheme = "none"
        rel material:binding = </Arena/Looks/FloorPhoto>
    }}''')
        parts[2] = parts[2][:-1] + f'''    def Material "FloorPhoto"
    {{
        token outputs:surface.connect = </Arena/Looks/FloorPhoto/Shader.outputs:surface>
        def Shader "Shader"
        {{
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor.connect = </Arena/Looks/FloorPhoto/Tex.outputs:rgb>
            float inputs:roughness = 0.95
            token outputs:surface
        }}
        def Shader "St"
        {{
            uniform token info:id = "UsdPrimvarReader_float2"
            token inputs:varname = "st"
            float2 outputs:result
        }}
        def Shader "Tex"
        {{
            uniform token info:id = "UsdUVTexture"
            asset inputs:file = @{ft['file']}@
            float2 inputs:st.connect = </Arena/Looks/FloorPhoto/St.outputs:result>
            float3 outputs:rgb
        }}
    }}
}}'''
    parts.append('    def Xform "Walls"\n    {')
    posts = set()
    for i, (a, b) in enumerate(segments(L)):
        v = b - a
        length = float(np.linalg.norm(v))
        mid = (a + b) / 2
        yaw = math.degrees(math.atan2(v[1], v[0]))
        parts.append(cube(f'Panel_{i}', (mid[0], mid[1], p['height'] / 2),
                          (length, p['thickness'], p['height']), yaw, 'Panel', indent='        '))
        n = max(1, round(length / p['post_spacing']))
        for k in range(n + 1):
            q = a + v * k / n
            posts.add((round(q[0], 3), round(q[1], 3)))
    parts.append('    }\n    def Xform "Posts"\n    {')
    for i, (x, y) in enumerate(sorted(posts)):
        parts.append(cylinder(f'Post_{i}', x, y, p['post_radius'], p['post_height'], 'Post'))
    parts.append('    }\n    def Xform "Trays"\n    {')
    t = L['tray']
    sx, sy, sz = t['size']
    th = t['wall']
    for i, (x, y, yaw) in enumerate(t['poses']):
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        def at(dx, dy, z):
            return (x + c * dx - s * dy, y + s * dx + c * dy, z)
        parts.append(f'        def Xform "Tray_{i}"\n        {{')
        for name, off, size in [('Bottom', (0, 0, th / 2), (sx, sy, th)),
                                ('Front', (sx / 2, 0, sz / 2), (th, sy, sz)),
                                ('Back', (-sx / 2, 0, sz / 2), (th, sy, sz)),
                                ('Left', (0, sy / 2, sz / 2), (sx, th, sz)),
                                ('Right', (0, -sy / 2, sz / 2), (sx, th, sz))]:
            parts.append(cube(name, at(*off), size, yaw, 'Tray', indent='            '))
        parts.append('        }')
    parts.append('    }\n    def Xform "Boxes"\n    {')
    b = L['box']
    bx, by, bz = b['size']
    for i, (x, y, yaw) in enumerate(b['poses']):
        parts.append(f'''        def Xform "Box_{i}" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
        {{
            float physics:mass = {b['mass']}
            double3 xformOp:translate = ({x}, {y}, {bz / 2})
            float3 xformOp:rotateXYZ = (0, 0, {yaw})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
{cube('Body', (0, 0, 0), (bx, by, bz), 0, 'Cardboard', indent='            ')}
        }}''')
    parts.append('    }')
    bins = L.get('bins')
    if bins:  # 스캔으로 만든 수거함 USD를 자리마다 참조한다
        parts.append('    def Xform "Bins"\n    {')
        for i, (x, y, yaw) in enumerate(bins['poses']):
            parts.append(f'''        def Xform "Bin_{i}" (prepend references = @{bins['usd']}@)
        {{
            double3 xformOp:translate = ({x}, {y}, 0)
            float3 xformOp:rotateXYZ = (0, 0, {yaw})
            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateXYZ"]
        }}''')
        parts.append('    }')
    parts.append('}\n')
    return '\n'.join(parts)


def build_map(L, res):
    xs = [c[0] for s in segments(L) for c in s]
    ys = [c[1] for s in segments(L) for c in s]
    margin = 0.25
    x0, y0 = min(xs) - margin, min(ys) - margin
    W = int(math.ceil((max(xs) - min(xs) + 2 * margin) / res))
    H = int(math.ceil((max(ys) - min(ys) + 2 * margin) / res))
    gx, gy = np.meshgrid(x0 + (np.arange(W) + 0.5) * res, y0 + (np.arange(H) + 0.5) * res)
    pts = np.stack([gx, gy], -1)
    occ = np.zeros((H, W), bool)
    half = L['panel']['post_radius'] + res / 2
    for a, b in segments(L):
        v = b - a
        t = np.clip(((pts - a) @ v) / (v @ v), 0, 1)
        dist = np.linalg.norm(pts - (a + t[..., None] * v), axis=-1)
        occ |= dist <= half
    boxes = [(L['tray']['size'], q) for q in L['tray']['poses']]
    if L.get('bins'):
        boxes += [(L['bins']['size'], q) for q in L['bins']['poses']]
    for (sx, sy, _), (x, y, yaw) in boxes:
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        dx, dy = gx - x, gy - y
        u, w = c * dx + s * dy, -s * dx + c * dy
        occ |= (abs(u) <= sx / 2) & (abs(w) <= sy / 2)
    img = np.where(occ, 0, 254).astype(np.uint8)[::-1]  # pgm 첫 행 = 위쪽(+y)
    return img, (x0, y0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--layout', type=Path, default=ROOT / 'sim/assets/arena/layout.yaml')
    ap.add_argument('--usda', type=Path, default=ROOT / 'sim/assets/arena/arena.usda')
    ap.add_argument('--map', type=Path, default=ROOT / 'maps/arena')
    ap.add_argument('--resolution', type=float, default=0.05)
    a = ap.parse_args()
    L = yaml.safe_load(a.layout.read_text())
    a.usda.write_text(build_usda(L))
    img, (x0, y0) = build_map(L, a.resolution)
    H, W = img.shape
    a.map.with_suffix('.pgm').write_bytes(f'P5\n{W} {H}\n255\n'.encode() + img.tobytes())
    a.map.with_suffix('.yaml').write_text(
        f'image: {a.map.name}.pgm\nmode: trinary\nresolution: {a.resolution:.3f}\n'
        f'origin: [{x0:.3f}, {y0:.3f}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    print(a.usda, a.map.with_suffix('.pgm'), f'{W}x{H}')


if __name__ == '__main__':
    main()
