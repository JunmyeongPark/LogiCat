#!/usr/bin/env python3
"""Build a textured 3D asset (OBJ/MTL + USDA) of a brick-shaped drink carton from a handheld video.

Each of the six faces is taken from the video frame where it faces the camera best: its four corners (picked
by hand on a gridded frame, full-res px) are warped to a flat rectangle of the face's real size. The box is
measured (cm); the straw in its plastic wrapper, glued on the back, is added as a thin translucent cylinder.

Example:
  python3 tools/carton_asset_from_video.py ~/Downloads/IMG_3399.MOV sim/assets/chocoemon
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np

W, D, H = 4.8, 3.5, 11.5          # cm: front width, side depth, height (measured)
PX_PER_CM = 60

# face: (frame at 10 fps, corners TL, TR, BR, BL in full-res px, size (u cm, v cm))
FACES = {
    'front': (14, [(127, 333), (424, 327), (424, 1101), (167, 1109)], (W, H)),
    'side_text': (54, [(243, 260), (493, 253), (493, 1077), (269, 1073)], (D, H)),     # right of the front
    'back': (94, [(133, 229), (451, 253), (451, 1060), (171, 1060)], (W, H)),
    'side_barcode': (134, [(213, 133), (491, 131), (491, 1043), (244, 1037)], (D, H)),  # left of the front
    'top': (187, [(213, 523), (504, 517), (507, 920), (229, 940)], (D, W)),            # image long axis = width
    'bottom': (227, [(207, 460), (500, 473), (493, 867), (197, 873)], (D, W)),
}


def warp(img, quad, size):
    w, h = int(size[0] * PX_PER_CM), int(size[1] * PX_PER_CM)
    M = cv2.getPerspectiveTransform(np.float32(quad), np.float32([(0, 0), (w, 0), (w, h), (0, h)]))
    return cv2.warpPerspective(img, M, (w, h), flags=cv2.INTER_CUBIC, borderMode=cv2.BORDER_REPLICATE)


def box_faces():
    """quads (4 corner points, cm, counter-clockwise seen from outside) with uv corners matching the warped
    images (u right, v up). Origin: base centre, X across the front (width), Y depth, Z up. Front faces -Y."""
    x, y = W / 2, D / 2
    P = lambda a, b, c: (a, b, c)
    return {
        'front': [P(-x, -y, 0), P(x, -y, 0), P(x, -y, H), P(-x, -y, H)],
        'side_text': [P(x, -y, 0), P(x, y, 0), P(x, y, H), P(x, -y, H)],
        'back': [P(x, y, 0), P(-x, y, 0), P(-x, y, H), P(x, y, H)],
        'side_barcode': [P(-x, y, 0), P(-x, -y, 0), P(-x, -y, H), P(-x, y, H)],
        # top seen from above: image u along -Y.. (depth), image v (long) along X
        'top': [P(-x, -y, H), P(x, -y, H), P(x, y, H), P(-x, y, H)],
        'bottom': [P(-x, y, 0), P(x, y, 0), P(x, -y, 0), P(-x, -y, 0)],
    }


# uv for the 4 corners of each quad above (image is u right, v up; bottom-left = (0, 0))
UV = {'front': [(0, 0), (1, 0), (1, 1), (0, 1)], 'side_text': [(0, 0), (1, 0), (1, 1), (0, 1)],
      'back': [(0, 0), (1, 0), (1, 1), (0, 1)], 'side_barcode': [(0, 0), (1, 0), (1, 1), (0, 1)],
      'top': [(0, 1), (0, 0), (1, 0), (1, 1)], 'bottom': [(1, 1), (1, 0), (0, 0), (0, 1)]}


def straw(n=24, r=.3, z0=3.0, z1=12.6, lean=.08):
    """wrapped straw glued on the back face, leaning slightly; returns rings of points (cm)"""
    import math
    y = D / 2 + r
    rings = []
    for z in (z0, z1):
        cx = lean * (z - z0)
        rings.append([(cx + r * math.cos(2 * math.pi * i / n), y + r * math.sin(2 * math.pi * i / n), z)
                      for i in range(n)])
    return rings


def write(out, mass):
    s = .01                                   # cm -> m
    v, vt, groups = [], [], {}
    for name, quad in box_faces().items():
        b = len(v) + 1
        v += [(a * s, c * s, d * s) for a, c, d in quad]
        vt += UV[name]
        groups[name] = [((b, b), (b + 1, b + 1), (b + 2, b + 2), (b + 3, b + 3))]
    rings = straw()
    n = len(rings[0])
    b = len(v) + 1
    for ring in rings:
        v += [(a * s, c * s, d * s) for a, c, d in ring]
        vt += [(0, 0)] * n
    f = []
    for i in range(n):
        p, q = b + i, b + (i + 1) % n
        f.append(((p, p), (q, q), (q + n, q + n), (p + n, p + n)))
    top = len(v) + 1
    c = np.mean(rings[1], axis=0)
    v.append(tuple(c * s)); vt.append((0, 0))
    for i in range(n):                        # close the straw top
        p, q = b + n + i, b + n + (i + 1) % n
        f.append(((p, p), (q, q), (top, top)))
    groups['straw'] = f

    mats = {k: (f'{k}.png', 1.0, .45) for k in FACES}
    mats['straw'] = (None, .55, .1)
    with open(out / 'carton.mtl', 'w') as fh:
        for k, (tex, op, rough) in mats.items():
            fh.write(f'newmtl {k}\nKd 1 1 1\nKs .5 .5 .5\nNs 120\nd {op}\nPr {rough}\n'
                     + (f'map_Kd {tex}\n' if tex else '') + '\n')
    with open(out / 'carton.obj', 'w') as fh:
        fh.write('# drink carton asset from video (meters, Z up, base centre at origin)\nmtllib carton.mtl\n')
        fh.writelines(f'v {a:.6f} {b_:.6f} {c:.6f}\n' for a, b_, c in v)
        fh.writelines(f'vt {a:.4f} {b_:.4f}\n' for a, b_ in vt)
        for k, faces in groups.items():
            fh.write(f'g {k}\nusemtl {k}\n')
            fh.writelines('f ' + ' '.join(f'{a}/{t}' for a, t in face) + '\n' for face in faces)

    meshes, looks = [], []
    for k, faces in groups.items():
        used = sorted({a for face in faces for a, _ in face})
        rm = {a: i for i, a in enumerate(used)}
        P = ''.join(w.capitalize() for w in k.split('_'))
        tex, op, rough = mats[k]
        meshes.append(f'''
        def Mesh "{P}" (prepend apiSchemas = ["MaterialBindingAPI"])
        {{
            point3f[] points = [{', '.join(f'({v[a - 1][0]:.6f}, {v[a - 1][1]:.6f}, {v[a - 1][2]:.6f})' for a in used)}]
            int[] faceVertexCounts = [{', '.join(str(len(face)) for face in faces)}]
            int[] faceVertexIndices = [{', '.join(str(rm[a]) for face in faces for a, _ in face)}]
            texCoord2f[] primvars:st = [{', '.join(f'({vt[t - 1][0]:.4f}, {vt[t - 1][1]:.4f})' for face in faces for _, t in face)}] (interpolation = "faceVarying")
            uniform token subdivisionScheme = "none"
            rel material:binding = </Carton/Looks/{P}>
        }}''')
        colour = (f'color3f inputs:diffuseColor.connect = </Carton/Looks/{P}/Tex.outputs:rgb>' if tex
                  else 'color3f inputs:diffuseColor = (0.95, 0.95, 0.97)')
        texn = f'''
            def Shader "St" {{
                uniform token info:id = "UsdPrimvarReader_float2"
                token inputs:varname = "st"
                float2 outputs:result
            }}
            def Shader "Tex" {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./{tex}@
                float2 inputs:st.connect = </Carton/Looks/{P}/St.outputs:result>
                float3 outputs:rgb
            }}''' if tex else ''
        looks.append(f'''
        def Material "{P}" {{
            token outputs:surface.connect = </Carton/Looks/{P}/Surface.outputs:surface>
            def Shader "Surface" {{
                uniform token info:id = "UsdPreviewSurface"
                {colour}
                float inputs:opacity = {op}
                float inputs:roughness = {rough}
                token outputs:surface
            }}{texn}
        }}''')
    (out / 'carton.usda').write_text(f'''#usda 1.0
(
    defaultPrim = "Carton"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Carton" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{{
    float physics:mass = {mass}
    def Cube "Collision" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {{
        double size = 1
        uniform token purpose = "guide"
        double3 xformOp:translate = (0, 0, {H / 2 * s})
        float3 xformOp:scale = ({W * s}, {D * s}, {H * s})
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:scale"]
    }}
    def Scope "Visual"
    {{{''.join(meshes)}
    }}
    def Scope "Looks"
    {{{''.join(looks)}
    }}
}}
''')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('video', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('--mass', type=float, default=0.21, help='kg (190 mL, full)')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['ffmpeg', '-v', 'error', '-i', str(a.video), '-vf', 'fps=10', f'{tmp}/f_%03d.jpg'], check=True)
        for k, (fr, quad, size) in FACES.items():
            cv2.imwrite(str(a.out / f'{k}.png'), warp(cv2.imread(f'{tmp}/f_{fr:03d}.jpg'), quad, size))
    write(a.out, a.mass)
    print('wrote', *sorted(f.name for f in a.out.iterdir()))


if __name__ == '__main__':
    main()
