#!/usr/bin/env python3
"""Build a textured 3D asset (OBJ/MTL + USDA) of a small PET drink bottle with a sports cap from still photos.

Input: 6 side photos taken while turning the bottle about one turn (in order), one photo of the cap from above,
one of the base from below. Steps:
  1. GrabCut the bottle in each side photo (box given or default), per-row extent -> body axis and radius
  2. unwrap the label band (front 120 deg, inverse orthographic) of every side photo into a strip
  3. angle between consecutive photos from ORB matches of their strips; loop closed so they add up to 360 deg
  4. blend the strips into one label texture (each angle from the photo that saw it most head-on)
  5. cap-top and base textures from the top / bottom photos (circle fit around a given guess)
  6. lathe mesh from a slim-bottle profile: clear base, label sleeve, clear shoulder and neck, red cap,
     translucent drinking dome; OBJ/MTL and USDA with a cylinder collider + rigid body

Example:
  python3 tools/bottle_asset_from_photos.py ~/Downloads sim/assets/pokemon_bottle
"""
import argparse
import math
import os
from pathlib import Path

import cv2
import numpy as np

A_OUT = 2048                  # label texture width (360 deg)
NS = A_OUT // 3               # strip width = 120 deg
DEG_PER_PX = 360.0 / A_OUT
# measured on the bottle (cm): height 17, body dia 5.3, label 0.3..10.6 from the base, red cap 2.5 high / 10 cm round,
# white top 1.5 high, clear cover over the white dome reaching 0.4 down over the red cap
LABEL_TOP, LABEL_BOT = (17 - 10.6) / 17, (17 - 0.3) / 17   # label band as a fraction of the height (from the top)

# side photos: image number -> rough bottle box (x0, x1, y0, y1) as fractions of the image
SIDE_BOXES = {3385: (.28, .63, .14, .92), 3386: (.30, .70, .06, .91), 3387: (.22, .58, .10, .90),
              3388: (.25, .62, .10, .90), 3389: (.22, .60, .12, .95), 3390: (.22, .60, .11, .95)}


def segment(img, box, work=1008):
    s = work / img.shape[0]
    sm = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    h, w = sm.shape[:2]
    x0, x1, y0, y1 = box
    rect = (int(x0 * w), int(y0 * h), int((x1 - x0) * w), int((y1 - y0) * h))
    m = np.zeros((h, w), np.uint8)
    cv2.grabCut(sm, m, rect, np.zeros((1, 65)), np.zeros((1, 65)), 6, cv2.GC_INIT_WITH_RECT)
    m = ((m == 1) | (m == 3)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    m = (lab == 1 + np.argmax(st[1:, 4])).astype(np.uint8)
    return m, s


def body_geometry(mask, s):
    """top/bottom row and body axis/radius (full-res px). Rows are filled left..right (dark print makes holes)."""
    rows = np.nonzero(mask.any(1))[0]
    top, bot = rows[0], rows[-1]
    H = bot - top
    cs, rs = [], []
    for y in range(int(top + .45 * H), int(top + .85 * H)):
        xs = np.nonzero(mask[y])[0]
        if len(xs):
            cs.append((xs[0] + xs[-1]) / 2)
            rs.append((xs[-1] - xs[0]) / 2)
    return top / s, bot / s, np.median(cs) / s, np.percentile(rs, 75) / s


def unwrap(img, top, bot, cx, r, rows):
    H = bot - top
    ys = np.linspace(top + LABEL_TOP * H, top + LABEL_BOT * H, rows).astype(np.float32)
    xs = (cx + r * np.sin(np.linspace(-np.pi / 3, np.pi / 3, NS))).astype(np.float32)
    mx, my = np.meshgrid(xs, ys)
    return cv2.remap(img, mx, my, cv2.INTER_AREA)


def strip_shift(a, b, min_deg=25, max_deg=95):
    """turn from photo a to photo b in strip px: patches of a's right half searched in b, only for forward
    turns of min..max deg (the bottle is always turned the same way); median of the 3 best matches"""
    g = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2GRAY).astype(np.float32)
    ga, gb = g(a), g(b)
    m = ga.shape[0] // 10
    res = []
    for c0 in range(int(NS * .4), int(NS * .85), 20):
        R = cv2.matchTemplate(gb, ga[m:-m, c0:c0 + 90], cv2.TM_CCOEFF_NORMED)
        lo, hi = max(0, c0 - int(max_deg / DEG_PER_PX)), max(1, c0 - int(min_deg / DEG_PER_PX))
        if hi <= lo:
            continue
        _, mv, _, ml = cv2.minMaxLoc(R[:, lo:hi])
        res.append((mv, c0 - (ml[0] + lo)))
    res.sort(reverse=True)
    return float(np.median([r[1] for r in res[:3]])), res[0][0]


def label_texture(dirpath, rows):
    strips = []
    for i, box in SIDE_BOXES.items():
        img = cv2.imread(str(dirpath / f'IMG_{i}.jpg'))
        m, s = segment(img, box)
        top, bot, cx, r = body_geometry(m, s)
        strips.append(unwrap(img, top, bot, cx, r, rows))
        print(f'IMG_{i}: bottle rows {top:.0f}-{bot:.0f}, axis x {cx:.0f}, body radius {r:.0f} px')
    n = len(strips)
    steps = []
    for k in range(n):
        d, votes = strip_shift(strips[k], strips[(k + 1) % n])
        steps.append(d)
        print(f'  turn {k}->{(k + 1) % n}: {d * DEG_PER_PX:6.1f} deg (match {votes:.2f})')
    # the photos go once round: the last -> first step closes the loop, so scale the steps to add up to 360 deg
    loop = sum(steps)
    scale = A_OUT / loop
    off = np.concatenate([[0], np.cumsum(steps[:-1])]) * scale
    print(f'  loop {loop * DEG_PER_PX:.0f} deg -> scale {scale:.3f}')
    # per angle: the photo that saw it most head-on, feathered
    half = NS / 2
    acc = np.zeros((rows, A_OUT, 3))
    ws = np.zeros(A_OUT)
    for k, st in enumerate(strips):
        c = np.arange(NS)
        t = np.round(c - half + off[k]).astype(int) % A_OUT
        w = np.cos((c - half) / half * np.pi / 3) ** 12
        for ci in range(NS):
            acc[:, t[ci]] += st[:, ci] * w[ci]
            ws[t[ci]] += w[ci]
    tex = (acc / np.maximum(ws, 1e-9)[None, :, None]).astype(np.uint8)
    if (ws == 0).any():
        tex = cv2.inpaint(tex, np.repeat((ws == 0)[None], rows, 0).astype(np.uint8) * 255, 5, cv2.INPAINT_TELEA)
    return tex


def disc_texture(path, guess):
    img = cv2.imread(str(path))
    gx, gy, gr = guess[0] * img.shape[1], guess[1] * img.shape[0], guess[2] * img.shape[1]
    g = cv2.medianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), 7)
    c = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, 1.5, 20, param1=100, param2=40,
                         minRadius=int(gr * .75), maxRadius=int(gr * 1.25))
    cs = [cc for cc in (c[0] if c is not None else []) if math.hypot(cc[0] - gx, cc[1] - gy) < gr * .35]
    x, y, r = cs[0] if cs else (gx, gy, gr)
    r = int(r)
    crop = cv2.resize(img[int(y - r):int(y + r), int(x - r):int(x + r)], (512, 512), interpolation=cv2.INTER_AREA)
    m = np.zeros((512, 512), np.uint8)
    cv2.circle(m, (256, 256), 255, 255, -1)
    crop[m == 0] = crop[m > 0].mean(0)
    return crop


def spout_texture(top_disc, white_r_px=112):
    """Top of the white insert seen from above: centre the crop on the red spout (the small red disc inside the
    white) and keep only the white insert around it."""
    hsv = cv2.cvtColor(top_disc, cv2.COLOR_BGR2HSV)
    red = (((hsv[..., 0] < 10) | (hsv[..., 0] > 165)) & (hsv[..., 1] > 90)).astype(np.uint8)
    n, lab, st, cen = cv2.connectedComponentsWithStats(red)
    best = None
    for k in range(1, n):
        x, y, w, h, area = st[k]
        fill = area / max(w * h, 1)
        if 300 < area < 20000 and .6 < w / h < 1.6 and fill > .6:           # small solid round blob
            if best is None or area > st[best][4]:
                best = k
    if best is None:
        print('red spout not found; keeping the plain top')
        return top_disc
    cx, cy = cen[best]
    print(f'red spout at ({cx:.0f}, {cy:.0f}) in top.png')
    r = white_r_px
    pad = cv2.copyMakeBorder(top_disc, r, r, r, r, cv2.BORDER_REPLICATE)
    crop = pad[int(cy):int(cy) + 2 * r, int(cx):int(cx) + 2 * r]
    crop = cv2.resize(crop, (512, 512), interpolation=cv2.INTER_CUBIC)
    m = np.zeros((512, 512), np.uint8)
    cv2.circle(m, (256, 256), 230, 255, -1)
    white = np.median(crop[m > 0][np.argsort(crop[m > 0].sum(1))[-2000:]], axis=0)   # brightest = insert white
    crop[m == 0] = white
    return crop


CHAMFER = 0.5 / 2.65          # width of the small flat between two hexagon faces, in body apothems (0.5 cm)


def hex_section(sub_main=8, sub_chamfer=2):
    """Body cross-section: a hexagon (a face centred at angle 0) whose corners are pressed into small flats ->
    12 faces; the flats are at distance 1, on the circle of the round base, so blending circle -> section keeps
    them fixed while the main faces sink in. Returns sample angles (exact corners + points along each face), the polar radius of the
    section at each, and u = arc length / perimeter (so the label is not stretched across the flats)."""
    # the pressed flats lie on the round base's circle: their distance from the axis is 1 (= the circle radius),
    # the six main faces sit inside it
    main = (1 + CHAMFER / (2 * math.sqrt(3))) * math.sqrt(3) / 2
    faces = []
    for k in range(6):
        faces.append((math.radians(60 * k), main))
        faces.append((math.radians(60 * k + 30), 1.0))

    def rad(t):
        return min(a / math.cos(t - f) for f, a in faces if math.cos(t - f) > 1e-6)

    def corner(f1, f2):
        (p1, a1), (p2, a2) = f1, f2
        det = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2)
        x = (a1 * math.sin(p2) - a2 * math.sin(p1)) / det
        y = (math.cos(p1) * a2 - math.cos(p2) * a1) / det
        return math.atan2(y, x) % (2 * math.pi)

    cs = [corner(faces[i - 1], faces[i]) for i in range(12)]          # corner before face i
    ang = []
    for i in range(12):
        t0, t1 = cs[i], cs[(i + 1) % 12]
        if t1 <= t0:
            t1 += 2 * math.pi
        m = sub_main if i % 2 == 0 else sub_chamfer
        # points on a straight face: equal steps along the face, not in angle
        p0 = np.array([rad(t0) * math.cos(t0), rad(t0) * math.sin(t0)])
        p1 = np.array([rad(t1) * math.cos(t1), rad(t1) * math.sin(t1)])
        for j in range(m):
            q = p0 + (p1 - p0) * j / m
            ang.append(math.atan2(q[1], q[0]))
    # start at the centre of face 0 (label front faces a flat)
    k0 = int(np.argmin([abs(math.remainder(t, 2 * math.pi)) for t in ang]))
    ang = ang[k0:] + ang[:k0]
    ang = [t % (2 * math.pi) for t in ang]
    ang = [ang[0]] + [t if t > ang[0] else t + 2 * math.pi for t in ang[1:]]
    ang.append(ang[0] + 2 * math.pi)
    rr = [rad(t) for t in ang]
    pts = np.array([[r * math.cos(t), r * math.sin(t)] for r, t in zip(rr, ang)])
    seglen = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    u = np.concatenate([[0], np.cumsum(seglen)]) / seglen.sum()
    return ang, rr, u


def bottle_profile(R, H):
    """Segments bottom -> top: (material, [(z, r, v, hexness)]). Measured in cm (height 17, body 5.3 across the
    flats, label 0.3..10.6, red cap 2.5 high / 10 cm round, white top 1.5, clear cover radius 1.1 reaching 0.4 cm
    down into the red cap) and scaled to H, R. hexness 1 = hexagonal body section (r is then the apothem),
    r is the base-circle radius = distance to the pressed flats (5.3 cm dia);
    0 = round; round up to 1.5 cm from the base, then blends into the hexagon by ~2.7 cm; the shoulder
    blends back to round. Diameter is constant from the base up to the shoulder."""
    zc = lambda c: c / 17 * H
    rc = lambda c: c / 2.65 * R
    lab = lambda c: (c - 0.3) / 10.3
    cap_r = 10 / math.pi / 2
    B = 2.65
    seg = [('clear', [(0, .88 * B, 0), (.08, .97 * B, 0), (.2, B, 0), (.3, B, 0)]),     # rounded bottom edge
           ('label', [(.3, B, 0), (1.5, B, 0), (1.8, B, .25), (2.1, B, .6), (2.4, B, .88), (2.7, B, 1),  # round -> hex
                      (9.6, B, 1), (10.0, .965 * B, 1), (10.3, .92 * B, 1), (10.6, .86 * B, 1)]),          # shoulder
           ('clear', [(10.6, .86 * B, 1), (11.2, .72 * B, .5), (11.8, .58 * B, 0), (12.2, .53 * B, 0),
                      (12.75, .53 * B, 0)]),
           # top part from IMG_3396 (proportions in px, scaled by the 10 cm-round red cap):
           ('ring', [(12.75, .53 * B, 0), (12.75, 1.75, 0), (12.95, 1.75, 0), (12.95, .53 * B, 0)]),  # white flange
           ('cap', [(12.95, 1.40, 0), (13.0, cap_r, 0), (13.5, cap_r, 0), (13.5, cap_r - .07, 0),     # tamper band
                    (13.56, cap_r - .07, 0), (13.56, cap_r, -.025), (15.05, cap_r, -.025),          # groove, ribbed cap
                    (15.05, 1.30, 0), (15.5, 1.30, 0), (15.5, 1.1, 0)]),                            # toothed collar
           ('dome', [(15.5, 1.0, 0), (16.7, 1.0, 0), (16.75, .95, 0)]),                             # white insert
           ('cover', [(15.1, 1.1, 0), (16.96, 1.1, 0), (17.0, 1.06, 0)])]                          # clear cap
    return [(mat, [(zc(z), rc(r), lab(z) if mat == 'label' else 0, h) for z, r, h in prof]) for mat, prof in seg]


def lathe(seg):
    ang, shape, us = hex_section()
    n = len(ang) - 1
    v, vt, groups = [], [], {}

    def ring_xy(r, h, angs=None):
        if angs is not None:                     # round part; h < 0: vertical ribs, |h| = groove depth
            return [(r * (1 - (-h if h < 0 and i % 2 else 0)) * math.cos(t),
                     r * (1 - (-h if h < 0 and i % 2 else 0)) * math.sin(t)) for i, t in enumerate(angs)]
        return [((h * f + (1 - h)) * r * math.cos(t), (h * f + (1 - h)) * r * math.sin(t)) for t, f in zip(ang, shape)]

    n_round = 96
    round_ang = [2 * math.pi * i / n_round for i in range(n_round + 1)]
    round_u = [i / n_round for i in range(n_round + 1)]
    for mat, prof in seg:
        base = len(v)
        rnd = all(h <= 0 for *_, h in prof)
        n = n_round if rnd else len(ang) - 1
        for z, r, tv, h in prof:
            xy = ring_xy(r, h, round_ang) if rnd else ring_xy(r, h)
            for (x, y), u in zip(xy, round_u if rnd else us):
                v.append((x, y, z))
                vt.append((u, tv))
        for k in range(len(prof) - 1):
            for i in range(n):
                p0 = base + k * (n + 1) + i + 1
                groups.setdefault(mat, []).append(((p0, p0), (p0 + 1, p0 + 1), (p0 + n + 2, p0 + n + 2), (p0 + n + 1, p0 + n + 1)))
    # caps: base (photo from below) and top of the clear cover (photo from above)
    dome = next(prof for mat, prof in seg if mat == 'dome')
    # base (photo from below), top of the white insert (red spout centred), plain clear top of the cover
    for mat, (z, r, _, h), flip in (('base', seg[0][1][0], True), ('top', dome[-1], False),
                                    ('cover', seg[-1][1][-1], False)):
        c0 = len(v) + 1
        v.append((0, 0, z)); vt.append((.5, .5))
        n = len(ang) - 1 if h > 0 else n_round
        xy = (ring_xy(r, h) if h > 0 else ring_xy(r, 0, round_ang))[:n]
        rmax = max(math.hypot(x, y) for x, y in xy)
        for x, y in xy:
            v.append((x, y, z))
            vt.append((.5 - .5 * x / rmax if flip else .5 + .5 * x / rmax, .5 + .5 * y / rmax))
        for i in range(n):
            a_, b_ = c0 + 1 + i, c0 + 1 + (i + 1) % n
            tri = (c0, b_, a_) if flip else (c0, a_, b_)
            groups.setdefault(mat, []).append(tuple((k, k) for k in tri))
    return v, vt, groups


# name: (texture or None, rgb, opacity, roughness, metallic)
MATERIALS = {'label': ('label.png', None, 1.0, .25, 0.), 'clear': (None, (.92, .96, 1.0), .25, .05, 0.),
             'cap': (None, (.80, .05, .06), 1.0, .35, 0.), 'dome': (None, (.96, .96, .96), 1.0, .3, 0.), 'ring': (None, (.97, .97, .96), 1.0, .4, 0.), 'cover': (None, (.95, .97, 1.0), .2, .03, 0.),
             'base': ('base.png', None, .45, .05, 0.), 'top': ('top.png', None, 1.0, .3, 0.)}


def write_obj(out, v, vt, groups):
    with open(out / 'bottle.mtl', 'w') as fh:
        for name, (tex, rgb, op, rough, met) in MATERIALS.items():
            fh.write(f'newmtl {name}\nKd {" ".join(f"{c:.3f}" for c in (rgb or (1, 1, 1)))}\nKs 1 1 1\nNs 400\n'
                     f'd {op}\nPr {rough}\nPm {met}\n' + (f'map_Kd {tex}\n' if tex else '') + '\n')
    with open(out / 'bottle.obj', 'w') as fh:
        fh.write('# PET bottle asset from photos (meters, Z up, base at z=0)\nmtllib bottle.mtl\n')
        fh.writelines(f'v {x:.6f} {y:.6f} {z:.6f}\n' for x, y, z in v)
        fh.writelines(f'vt {a:.5f} {b:.5f}\n' for a, b in vt)
        for name, faces in groups.items():
            fh.write(f'g {name}\nusemtl {name}\n')
            fh.writelines('f ' + ' '.join(f'{a}/{b}' for a, b in f) + '\n' for f in faces)


def write_usda(out, radius, height, mass, v, vt, groups):
    meshes, mats = [], []
    for name, faces in groups.items():
        tex, rgb, op, rough, met = MATERIALS[name]
        used = sorted({a for f in faces for a, _ in f})
        remap = {a: k for k, a in enumerate(used)}
        idx = [remap[a] for f in faces for a, _ in f]
        st = [vt[b - 1] for f in faces for _, b in f]
        P = name.capitalize()
        meshes.append(f'''
        def Mesh "{P}" (prepend apiSchemas = ["MaterialBindingAPI"])
        {{
            point3f[] points = [{', '.join(f'({v[a - 1][0]:.6f}, {v[a - 1][1]:.6f}, {v[a - 1][2]:.6f})' for a in used)}]
            int[] faceVertexCounts = [{', '.join(str(len(f)) for f in faces)}]
            int[] faceVertexIndices = [{', '.join(map(str, idx))}]
            texCoord2f[] primvars:st = [{', '.join(f'({a:.5f}, {b:.5f})' for a, b in st)}] (interpolation = "faceVarying")
            uniform token subdivisionScheme = "none"
            uniform bool doubleSided = 1
            rel material:binding = </Bottle/Looks/{P}>
        }}''')
        colour = (f'color3f inputs:diffuseColor.connect = </Bottle/Looks/{P}/Tex.outputs:rgb>' if tex else
                  f'color3f inputs:diffuseColor = ({rgb[0]}, {rgb[1]}, {rgb[2]})')
        texnodes = f'''
            def Shader "St" {{
                uniform token info:id = "UsdPrimvarReader_float2"
                token inputs:varname = "st"
                float2 outputs:result
            }}
            def Shader "Tex" {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./{tex}@
                float2 inputs:st.connect = </Bottle/Looks/{P}/St.outputs:result>
                float3 outputs:rgb
            }}''' if tex else ''
        mats.append(f'''
        def Material "{P}" {{
            token outputs:surface.connect = </Bottle/Looks/{P}/Surface.outputs:surface>
            def Shader "Surface" {{
                uniform token info:id = "UsdPreviewSurface"
                {colour}
                float inputs:opacity = {op}
                float inputs:ior = 1.5
                float inputs:roughness = {rough}
                float inputs:metallic = {met}
                float inputs:clearcoat = 1
                float inputs:clearcoatRoughness = 0.05
                token outputs:surface
            }}{texnodes}
        }}''')
    (out / 'bottle.usda').write_text(f'''#usda 1.0
(
    defaultPrim = "Bottle"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Bottle" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{{
    float physics:mass = {mass}
    def Cylinder "Collision" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {{
        uniform token axis = "Z"
        double radius = {radius}
        double height = {height * 13 / 17}
        uniform token purpose = "guide"
        double3 xformOp:translate = (0, 0, {height * 13 / 17 / 2})
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Cylinder "CapCollision" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {{
        uniform token axis = "Z"
        double radius = {radius * 10 / math.pi / 2 / 2.65}
        double height = {height * 4 / 17}
        uniform token purpose = "guide"
        double3 xformOp:translate = (0, 0, {height * 15 / 17})
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Scope "Visual"
    {{{''.join(meshes)}
    }}
    def Scope "Looks"
    {{{''.join(mats)}
    }}
}}
''')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('photos', type=Path, help='folder with IMG_3385..3392.jpg')
    p.add_argument('out', type=Path)
    p.add_argument('--top', default='3391:.40,.65,.15', help='IMG:cx,cy,r (fractions of image width, height, width) cap seen from above')
    p.add_argument('--base', default='3392:.40,.64,.17', help='IMG:cx,cy,r bottom seen from below')
    p.add_argument('--radius', type=float, default=0.0265, help='body radius, m (5.3 cm dia)')
    p.add_argument('--height', type=float, default=0.17, help='overall height incl. cap, m')
    p.add_argument('--mass', type=float, default=0.26, help='kg (full)')
    a = p.parse_args()
    a.photos = Path(os.path.expanduser(a.photos))
    a.out.mkdir(parents=True, exist_ok=True)
    rows = int(A_OUT * a.height * (LABEL_BOT - LABEL_TOP) / (2 * math.pi * a.radius))
    cv2.imwrite(str(a.out / 'label.png'), label_texture(a.photos, rows))
    for name, spec in (('top', a.top), ('base', a.base)):
        num, g = spec.split(':')
        d = disc_texture(a.photos / f'IMG_{num}.jpg', [float(x) for x in g.split(',')])
        cv2.imwrite(str(a.out / f'{name}.png'), spout_texture(d) if name == 'top' else d)
    v, vt, groups = lathe(bottle_profile(a.radius, a.height))
    write_obj(a.out, v, vt, groups)
    write_usda(a.out, a.radius, a.height, a.mass, v, vt, groups)
    print('wrote', *sorted(f.name for f in a.out.iterdir()))


if __name__ == '__main__':
    main()
