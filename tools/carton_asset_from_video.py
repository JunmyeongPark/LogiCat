#!/usr/bin/env python3
"""Build a textured 3D asset (OBJ/MTL + USDA) of a brick-shaped drink carton from a handheld video.

Each of the six faces is taken from the video frame where it faces the camera best: its four corners (picked
by hand on a gridded frame, full-res px) are warped to a flat rectangle of the face's real size. The box is
measured (cm); the straw glued on the back is left out.

Example:
  python3 tools/carton_asset_from_video.py ~/Downloads/IMG_3399.MOV sim/assets/chocoemon
"""
import argparse
import math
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


# Matcha-emong (same carton): one photo per face (IMG_3400..3405), corners TL, TR, BR, BL in full-res px
PHOTO_FACES = {
    'front': (0, [(944, 832), (1828, 820), (1800, 3080), (976, 3080)], (W, H)),   # left edge inside the white side
    'side_text': (1, [(1032, 628), (1850, 608), (1820, 3432), (1048, 3400)], (D, H)),
    'back': (2, [(760, 600), (1968, 592), (1928, 3392), (820, 3392)], (W, H)),
    'side_barcode': (3, [(948, 880), (1792, 828), (1832, 3740), (1048, 3720)], (D, H)),
    'top': (4, [(1000, 1628), (1992, 1672), (1988, 3280), (840, 3200)], (D, W)),
    'bottom': (5, [(1032, 1352), (2000, 1352), (2000, 2752), (1000, 2720)], (D, W)),
}
PAINT_HUE = (15, 35)   # hue range of the main paint next to the corner strip (yellow on chocoemon)
STRIP_HUE = None       # matcha-emong: the strip is darker green than its white side panel; width = rightmost strip px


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


CHAMFER_FRONT = 1.0          # the pressed corner's cut reaches this x strip width along the wide face (45 deg)
STEP_U, STEP_V = 0.05, 0.2   # cm grid of the walls


def strip_width(tex_path):
    """brown strip width (cm) at the left edge of a side texture, per row (row 0 = top). Brown/red/white
    columns from the left until the yellow paint starts."""
    hsv = cv2.cvtColor(cv2.imread(str(tex_path)), cv2.COLOR_BGR2HSV)
    if STRIP_HUE is not None:
        strip = (hsv[..., 0] >= STRIP_HUE[0]) & (hsv[..., 0] <= STRIP_HUE[1]) & (hsv[..., 1] > 80)
        lim = int(1.2 * PX_PER_CM)
        strip = cv2.morphologyEx(strip[:, :lim].astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 3), np.uint8)) > 0
        last = np.array([lim - 1 - np.argmax(r[::-1]) if r.any() else 0 for r in strip])
        last = cv2.medianBlur(last.astype(np.uint8).reshape(-1, 1), 15).ravel()
        last = cv2.GaussianBlur(last.astype(np.float32).reshape(-1, 1), (1, 0), 4).ravel()
        # the strip edge on a white panel is noisy row to row (text, glare): use one width for the whole height
        return np.full(len(last), (np.median(last) + 1) / PX_PER_CM)
    yellow = (hsv[..., 0] >= PAINT_HUE[0]) & (hsv[..., 0] <= PAINT_HUE[1]) & (hsv[..., 1] > 150)
    h, w = yellow.shape
    run = np.ones((h, w), bool)
    for k in range(4):                                     # 4 yellow px in a row
        run &= np.roll(yellow, -k, axis=1)
    lim = int(1.2 * PX_PER_CM)
    first = np.array([np.argmax(r[:lim]) if r[:lim].any() else 0 for r in run])
    first = cv2.medianBlur(first.astype(np.uint8).reshape(-1, 1), 15).ravel()
    first = cv2.GaussianBlur(first.astype(np.float32).reshape(-1, 1), (1, 0), 4).ravel()
    return first / PX_PER_CM


def strip_texture(side_png, out_png, width_cm=0.6):
    """texture for a pressed corner: the strip's vertical text column, centred on the strip's brown"""
    img = cv2.imread(str(side_png))
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    lim = int(.8 * PX_PER_CM)
    if STRIP_HUE is not None:                              # white panel next to the strip: search inside the strip
        lim = int(np.median(strip_width(side_png)) * PX_PER_CM)
    white = (hsv[:, :lim, 1] < 70) & (hsv[:, :lim, 2] > 170)
    col = white[80:-80].sum(0).astype(float)
    tw = int(.2 * PX_PER_CM)                               # text column ~2 mm wide
    c0 = int(np.argmax(np.convolve(col, np.ones(tw), 'valid')))
    txt = img[:, max(0, c0 - 2):c0 + tw + 3].copy()
    yellow = (hsv[..., 0] >= PAINT_HUE[0]) & (hsv[..., 0] <= PAINT_HUE[1]) & (hsv[..., 1] > 150)
    brown = np.median(img[:, :lim][~white & ~yellow[:, :lim]], axis=0)
    w = int(width_cm * PX_PER_CM)
    out = np.empty((img.shape[0], w, 3), np.uint8)
    out[:] = brown
    x0 = (w - txt.shape[1]) // 2
    ty = cv2.cvtColor(txt, cv2.COLOR_BGR2HSV)
    txt[(ty[..., 0] >= 12) & (ty[..., 0] <= 40) & (ty[..., 1] > 110)] = brown    # yellow paint creeping in
    out[:, x0:x0 + txt.shape[1]] = txt
    cv2.imwrite(str(out_png), out)
    print(f'{out_png.name}: text column at {c0 / PX_PER_CM:.2f} cm, centred')
    return width_cm


def walls(out):
    """walls as grids, counter-clockwise seen from above. Two corners (start of each side wall) are pressed:
    cut flat across, from w(z) along the side to CHAMFER_FRONT * w(z) along the wide face before it, w(z) = the
    brown strip width at that height. Every row of a wall spans exactly between its cut edges.
    Returns {name: (points[rows][cols], uvs)} incl. 'cut_<side>' surfaces with their own texture."""
    x, y = W / 2, D / 2
    seq = [('front', (-x, -y), (x, -y)), ('side_text', (x, -y), (x, y)),
           ('back', (x, y), (-x, y)), ('side_barcode', (-x, y), (-x, -y))]
    widths = {k: strip_width(out / f'{k}.png') for k in ('side_text', 'side_barcode')}
    tex_w = {k: strip_texture(out / f'{k}.png', out / f'cut_{k}.png') for k in widths}
    zs = np.linspace(0, H, int(round(H / STEP_V)) + 1)
    wz = lambda k, z: float(np.interp(H - z, np.linspace(0, H, len(widths[k])), widths[k]))
    res = {}
    for k, (name, p0, p1) in enumerate(seq):
        L = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
        e = ((p1[0] - p0[0]) / L, (p1[1] - p0[1]) / L)
        nxt = seq[(k + 1) % 4][0]
        ncol = int(round(L / STEP_U)) + 1
        pts, uv, cpts, cuv = [], [], [], []
        for z in zs:
            s0 = wz(name, z) if name in widths else 0.0
            s1 = L - CHAMFER_FRONT * wz(nxt, z) if nxt in widths else L
            ss = np.linspace(s0, s1, ncol)
            pts.append([(p0[0] + e[0] * t, p0[1] + e[1] * t, z) for t in ss])
            uv.append([(t / L, z / H) for t in ss])
            if name in widths:                             # the cut across this wall's start corner
                w_ = wz(name, z)
                pk = seq[k - 1]
                Lp = math.hypot(pk[2][0] - pk[1][0], pk[2][1] - pk[1][1])
                ep = ((pk[2][0] - pk[1][0]) / Lp, (pk[2][1] - pk[1][1]) / Lp)
                q = (p0[0] - ep[0] * CHAMFER_FRONT * w_, p0[1] - ep[1] * CHAMFER_FRONT * w_)
                r = (p0[0] + e[0] * w_, p0[1] + e[1] * w_)
                lam = np.linspace(0, 1, 7)
                cpts.append([(q[0] + (r[0] - q[0]) * l, q[1] + (r[1] - q[1]) * l, z) for l in lam])
                # text centred: the cut's width w_ maps onto the middle of the strip texture
                span = min(1.0, w_ * 1.0 / tex_w[name]) if tex_w[name] else 1
                cuv.append([(.5 + (l - .5) * span, z / H) for l in lam])
        res[name] = (pts, uv)
        if cpts:
            res['cut_' + name] = (cpts, cuv)
    return res


def write(out, mass):
    s = .01                                   # cm -> m
    v, vt, groups = [], [], {}
    wl = walls(out)
    for name, (pts, uv) in wl.items():
        R, C = len(pts), len(pts[0])
        b = len(v) + 1
        for r in range(R):
            v += [(a * s, c * s, d * s) for a, c, d in pts[r]]
            vt += uv[r]
        f = []
        for r in range(R - 1):
            for c in range(C - 1):
                p = b + r * C + c
                f.append(((p, p), (p + 1, p + 1), (p + C + 1, p + C + 1), (p + C, p + C)))
        groups[name] = f
    # top / bottom: fans over the walls' top / bottom rim (so the pressed corners are notched there too)
    for name, ri, up in (('top', -1, True), ('bottom', 0, False)):
        rim = []
        for wname in ('front', 'cut_side_text', 'side_text', 'back', 'cut_side_barcode', 'side_barcode'):
            rim += wl[wname][0][ri][:-1]
        b = len(v) + 1
        z = rim[0][2]
        v.append((0, 0, z * s)); vt.append((.5, .5))
        for px, py, _ in rim:
            v.append((px * s, py * s, z * s))
            vt.append(((py + D / 2) / D, (W / 2 - px) / W))
        n = len(rim)
        f = []
        for i in range(n):
            a_, c_ = b + 1 + i, b + 1 + (i + 1) % n
            f.append(((b, b), (a_, a_), (c_, c_)) if up else ((b, b), (c_, c_), (a_, a_)))
        groups[name] = f

    mats = {k: (f'{k}.png', 1.0, .45) for k in list(FACES) + ['cut_side_text', 'cut_side_barcode']}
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
    p.add_argument('video', type=Path, help='video, or the first of six face photos with --photos')
    p.add_argument('out', type=Path)
    p.add_argument('--photos', action='store_true', help='six photos numbered on from VIDEO (PHOTO_FACES order)')
    p.add_argument('--strip-hue', type=int, nargs=2, help='hue range of a strip darker than a white side panel')
    p.add_argument('--paint-hue', type=int, nargs=2, default=PAINT_HUE, help='OpenCV hue range of the main paint')
    p.add_argument('--mass', type=float, default=0.21, help='kg (190 mL, full)')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    globals()['PAINT_HUE'] = tuple(a.paint_hue)
    globals()['STRIP_HUE'] = tuple(a.strip_hue) if a.strip_hue else None
    if a.photos:
        stem, n0 = a.video.stem.rsplit('_', 1)
        for k, (i, quad, size) in PHOTO_FACES.items():
            src = a.video.with_name(f'{stem}_{int(n0) + i:0{len(n0)}d}{a.video.suffix}')
            cv2.imwrite(str(a.out / f'{k}.png'), warp(cv2.imread(str(src)), quad, size))
        write(a.out, a.mass)
        print('wrote', *sorted(f.name for f in a.out.iterdir()))
        return
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['ffmpeg', '-v', 'error', '-i', str(a.video), '-vf', 'fps=10', f'{tmp}/f_%03d.jpg'], check=True)
        for k, (fr, quad, size) in FACES.items():
            cv2.imwrite(str(a.out / f'{k}.png'), warp(cv2.imread(f'{tmp}/f_{fr:03d}.jpg'), quad, size))
    write(a.out, a.mass)
    print('wrote', *sorted(f.name for f in a.out.iterdir()))


if __name__ == '__main__':
    main()
