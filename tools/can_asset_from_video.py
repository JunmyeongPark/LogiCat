#!/usr/bin/env python3
"""Build a textured 3D can asset (OBJ/MTL + USDA) from a handheld video of the can being turned.

The video must show: the bottom lid, the top lid, then the can upright and turned one full turn by hand.
Steps:
  1. sample frames (ffmpeg, 15 fps)
  2. find the red can in each frame, unwrap its front 120 deg (inverse orthographic) into a strip
  3. rough per-frame rotation by ORB matching of consecutive strips, then refine each frame by registering
     it onto the growing panorama (less drift), keep the most head-on column per angle (sharp, no ghosts)
  4. one turn = where the barcode panel reappears (template match) -> 360 deg label texture
  5. lids cropped from frames given on the command line (circle fit)
  6. write a cylinder mesh with UVs: OBJ/MTL and a USDA with a cylinder collider + rigid body

Example:
  python3 tools/can_asset_from_video.py ~/Downloads/IMG_3384.MOV sim/assets/cola_can \
      --bottom 10:260,660,205 --top 34:368,632,180 --hero 94-102 \\
      --logo sim/assets/cola_can/src/logo.png
"""
import argparse
import math
import subprocess
import tempfile
from pathlib import Path

import cv2
import numpy as np

H_OUT, A_OUT = 512, 1024
NS = A_OUT // 3                      # strip width: 120 deg of the front face
DEG_PER_PX = 120.0 / NS


def red_can_strip(im):
    hsv = cv2.cvtColor(im, cv2.COLOR_BGR2HSV)
    m = (((hsv[..., 0] < 8) | (hsv[..., 0] > 170)) & (hsv[..., 1] > 120) & (hsv[..., 2] > 60)).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    n, _, st, _ = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    x, y, w, h, a = st[1 + np.argmax(st[1:, 4])]
    if not (h > 1.7 * w and a > 0.55 * w * h and w > 80):   # upright and mostly visible only
        return None
    r, cx = w / 2, x + w / 2
    xs = (cx + r * np.sin(np.linspace(-np.pi / 3, np.pi / 3, NS))).astype(np.float32)
    ys = np.linspace(y, y + h - 1, H_OUT).astype(np.float32)
    mx, my = np.meshgrid(xs, ys)
    return cv2.remap(im, mx, my, cv2.INTER_LINEAR)


def even_brightness(tex, red_l=122, sigma=6, paint_ab=(203, 183)):
    """Remove baked-in lighting (highlight/shadow streaks from the turning can) so the renderer's own lighting
    and gloss do the shading: the red paint's local brightness (normalized blur over paint pixels only) is
    divided out and set to one bright level; white text and silver bands get the same local gain."""
    lab = cv2.cvtColor(tex, cv2.COLOR_BGR2LAB).astype(np.float32)
    L = lab[..., 0]
    paint = (lab[..., 1] > 150).astype(np.float32)          # red paint only
    num = cv2.GaussianBlur(L * paint, (0, 0), sigma)
    den = cv2.GaussianBlur(paint, (0, 0), sigma)
    wide = cv2.GaussianBlur(L * paint, (0, 0), 6 * sigma) / np.maximum(cv2.GaussianBlur(paint, (0, 0), 6 * sigma), 1e-3)
    local = np.where(den > 0.05, num / np.maximum(den, 1e-3), wide)
    gain = np.clip(red_l / np.maximum(local, 20), 0.6, 2.5)
    lab[..., 0] = np.clip(L * gain, 0, 255)
    # one paint colour: red-hued pixels (including washed-out highlights) take the median paint chroma,
    # blended by how "red" they are so white lettering edges stay clean
    hsv = cv2.cvtColor(tex, cv2.COLOR_BGR2HSV).astype(np.float32)
    red = ((hsv[..., 0] < 12) | (hsv[..., 0] > 165)) & (hsv[..., 1] > 50)
    w = np.clip((hsv[..., 1] - 50) / 60, 0, 1) * red
    w = cv2.GaussianBlur(w, (0, 0), 1)[..., None]
    ab = np.array(paint_ab, np.float32)                     # vivid can red (sRGB ~ 225, 10, 30)
    lab[..., 1:] = w * ab + (1 - w) * lab[..., 1:]
    lab[..., 0] = w[..., 0] * (0.35 * lab[..., 0] + 0.65 * red_l) + (1 - w[..., 0]) * lab[..., 0]
    # white lettering: low saturation and brighter than the paint -> pure white with a soft edge
    wt = np.clip((lab[..., 0] - (red_l + 15)) / 50, 0, 1) * np.clip((90 - hsv[..., 1]) / 40, 0, 1)
    wt = cv2.GaussianBlur(wt, (0, 0), 0.7)
    lab[..., 0] = wt * 250 + (1 - wt) * lab[..., 0]
    lab[..., 1:] = wt[..., None] * 128 + (1 - wt[..., None]) * lab[..., 1:]
    out = cv2.cvtColor(np.clip(lab, 0, 255).astype(np.uint8), cv2.COLOR_LAB2BGR)
    blur = cv2.GaussianBlur(out, (0, 0), 1.5)
    return cv2.addWeighted(out, 1.6, blur, -0.6, 0)            # unsharp mask


def paste_logo(tex, logo_png, region=(0.22, 0.85, 0.18, 0.47), px_aspect=1.0, roll=0):
    """Replace the (video-blurred) white wordmark with a clean vector render: find the white lettering's box
    inside region (x0, x1, y0, y1 as fractions of the texture), paint it over with the paint red, draw the
    logo's alpha there in white. px_aspect = (texture px per m across) / (px per m up), so the logo keeps its
    real proportions; roll shifts the texture first (for a logo that straddles the u=0 seam)."""
    tex = np.roll(tex, roll, axis=1)
    h, w = tex.shape[:2]
    x0, x1, y0, y1 = int(region[0] * w), int(region[1] * w), int(region[2] * h), int(region[3] * h)
    roi = tex[y0:y1, x0:x1]
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    white = (hsv[..., 1] < 80) & (hsv[..., 2] > 170)
    white = cv2.morphologyEx(white.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8))
    ys, xs = np.nonzero(white)
    if len(xs) < 200:
        print('logo box not found, skipping logo')
        return np.roll(tex, -roll, axis=1)
    bx0, bx1 = np.percentile(xs, [1, 99]).astype(int) + x0
    by0, by1 = np.percentile(ys, [1, 99]).astype(int) + y0
    lg = cv2.imread(str(logo_png), cv2.IMREAD_UNCHANGED)
    lh = int(round((bx1 - bx0) * lg.shape[0] / lg.shape[1] / px_aspect))   # height from width, real proportions
    cy = (by0 + by1) // 2
    by0, by1 = cy - lh // 2, cy - lh // 2 + lh
    print(f'logo box x {bx0}-{bx1}, y {by0}-{by1}')
    out = tex.copy()
    red = np.median(tex[y0:y1, x0:x1][(hsv[..., 1] > 150)], axis=0)
    pad = 4
    m = np.zeros((h, w), np.float32)                       # feathered patch so no box edge shows
    m[by0 - pad:by1 + pad, bx0 - pad:bx1 + pad] = 1
    m = cv2.GaussianBlur(m, (0, 0), 3)[..., None]
    out = (m * red + (1 - m) * out).astype(np.uint8)
    a = cv2.resize(lg[..., 3], (bx1 - bx0, by1 - by0), interpolation=cv2.INTER_AREA).astype(np.float32)[..., None] / 255
    out[by0:by1, bx0:bx1] = (a * 250 + (1 - a) * out[by0:by1, bx0:bx1]).astype(np.uint8)
    return np.roll(out, -roll, axis=1)


def ean13_modules(code12):
    """95 bar modules (1 = black) of an EAN-13 for the 12 given digits (check digit added)."""
    d = [int(c) for c in code12]
    d.append((10 - sum(x * (3 if i % 2 else 1) for i, x in enumerate(d)) % 10) % 10)
    L = ['0001101', '0011001', '0010011', '0111101', '0100011', '0110001', '0101111', '0111011', '0110111', '0001011']
    G = [''.join('1' if c == '0' else '0' for c in l)[::-1] for l in L]
    R = [''.join('1' if c == '0' else '0' for c in l) for l in L]
    par = ['LLLLLL', 'LLGLGG', 'LLGGLG', 'LLGGGL', 'LGLLGG', 'LGGLLG', 'LGGGLL', 'LGLGLG', 'LGLGGL', 'LGGLGL'][d[0]]
    bits = '101' + ''.join((L if p_ == 'L' else G)[x] for p_, x in zip(par, d[1:7])) + '01010' \
        + ''.join(R[x] for x in d[7:]) + '101'
    return np.array([int(b) for b in bits])


def paste_barcode(tex, region=(0.11, 0.226, 0.18, 0.48), code='880109400001'):
    """Replace the warped, blurred barcode with a clean upright rectangle: white label, black EAN-13 bars running
    across the can (the code reads top -> bottom, as printed on the can)."""
    h, w = tex.shape[:2]
    x0, x1, y0, y1 = int(region[0] * w), int(region[1] * w), int(region[2] * h), int(region[3] * h)
    hsv = cv2.cvtColor(tex[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    pale = (hsv[..., 1] < 90).astype(np.uint8)
    pale = cv2.morphologyEx(pale, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    ys, xs = np.nonzero(pale)
    if len(xs) < 300:
        print('barcode not found, skipping')
        return tex
    bx0, bx1 = (np.percentile(xs, [8, 99.5]) + x0).astype(int)     # low pct: skip the slanted left edge
    by0, by1 = (np.percentile(ys, [1, 99]) + y0).astype(int)
    print(f'barcode box x {bx0}-{bx1}, y {by0}-{by1}')
    red = np.median(tex[y0:y1, x0:x1][hsv[..., 1] > 150], axis=0)
    out = tex.copy()
    m = np.zeros((h, w), np.float32)                     # erase the old one (wider than the box: it was slanted)
    m[by0 - 3:by1 + 3, int(region[0] * w):bx1 + 3] = 1
    m = cv2.GaussianBlur(m, (0, 0), 2)[..., None]
    out = (m * red + (1 - m) * out).astype(np.uint8)
    out[by0:by1, bx0:bx1] = 250                          # white label
    qz = max(2, (by1 - by0) // 14)                       # quiet zone
    bars = ean13_modules(code)
    ys_ = np.linspace(by0 + qz, by1 - qz, len(bars) + 1)
    mx = max(2, (bx1 - bx0) // 10)
    for k, b in enumerate(bars):
        if b:
            out[int(round(ys_[k])):int(round(ys_[k + 1])), bx0 + mx:bx1 - mx] = 25
    return out


def lid_brightness(img, target=185):
    """Lids: flatten the photo's shading to an even bright silver."""
    lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB).astype(np.float32)
    low = cv2.GaussianBlur(lab[..., 0], (0, 0), 25)
    lab[..., 0] = np.clip(lab[..., 0] - low + target, 0, 255)
    return cv2.cvtColor(lab.astype(np.uint8), cv2.COLOR_LAB2BGR)


def label_texture(frames, hero=None):
    strips = [red_can_strip(cv2.imread(str(f))) for f in frames]
    valid = [i for i, s in enumerate(strips) if s is not None]
    print(f'upright can in {len(valid)}/{len(frames)} frames')
    orb = cv2.ORB_create(3000)
    bf = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
    gray = lambda im: cv2.cvtColor(im, cv2.COLOR_BGR2GRAY)

    def shift(ka, da, kb, db, ox, lo, hi, bin_, min_votes):
        if da is None or db is None:
            return None
        sh = np.array([ka[m.queryIdx].pt[0] + ox - kb[m.trainIdx].pt[0] for m in bf.match(da, db)
                       if abs(kb[m.trainIdx].pt[1] - ka[m.queryIdx].pt[1]) < 12])
        if len(sh) < min_votes:
            return None
        h_, e_ = np.histogram(sh, bins=np.arange(lo, hi + bin_, bin_))
        j = np.argmax(h_)
        if h_[j] < min_votes:
            return None
        return float(np.median(sh[(sh >= e_[j] - bin_ / 2) & (sh < e_[j + 1] + bin_ / 2)]))

    # rough: consecutive strips (sign: content moving left = can turning toward +angle)
    step = {}
    for a, b in zip(valid, valid[1:]):
        d = shift(*orb.detectAndCompute(gray(strips[a]), None), *orb.detectAndCompute(gray(strips[b]), None),
                  0, -120, 120, 4, 6)
        step[b] = d or 0.0
    # refine: register each strip onto the panorama built so far
    half = NS / 2
    wcol = np.cos((np.arange(NS) - half) / half * np.pi / 3)
    pano = np.zeros((H_OUT, 3 * A_OUT, 3), np.uint8)
    pw = np.zeros(3 * A_OUT)

    def paste(i, off):
        for c in range(NS):
            t = int(round(c - half + off)) + A_OUT
            if wcol[c] > pw[t]:
                pw[t] = wcol[c]
                pano[:, t] = strips[i][:, c]

    off = {valid[0]: 0.0}
    paste(valid[0], 0.0)
    prev = valid[0]
    for i in valid[1:]:
        pred = off[prev] + step[i]
        lo = int(pred - half - 120) + A_OUT
        win = pano[:, lo:lo + NS + 240]
        mask = (pw[lo:lo + NS + 240][None].repeat(H_OUT, 0) > 0).astype(np.uint8) * 255
        r = shift(*orb.detectAndCompute(gray(win), mask), *orb.detectAndCompute(gray(strips[i]), None),
                  lo - A_OUT + half, pred - 150, pred + 150, 6, 10)
        off[i] = pred if r is None else r
        paste(i, off[i])
        prev = i
    # hero frame: the main logo comes from one sharp frame facing the camera (central ~100 deg, feathered edges),
    # not from slices of many frames that never line up perfectly
    if hero:
        cands = [i for i in valid if hero[0] <= i + 1 <= hero[1]]          # frame numbers are 1-based
        if cands:
            sharpness = lambda i: cv2.Laplacian(gray(strips[i])[40:-40, NS // 5:-NS // 5], cv2.CV_64F).var()
            h = max(cands, key=sharpness)
            print(f'hero frame {h + 1} for the logo')
            c0, c1 = int(NS * .08), int(NS * .92)
            alpha = np.clip(np.minimum(np.arange(NS) - c0, c1 - np.arange(NS)) / (NS * .08), 0, 1)[None, :, None]
            # drop background (table) that the perspective lets in at the strip edges: per row, bright grey runs
            # touching the left/right edge
            hsv = cv2.cvtColor(strips[h], cv2.COLOR_BGR2HSV)
            bg = (hsv[..., 1] < 70) & (hsv[..., 2] > 120)
            keep = np.ones(bg.shape, np.float32)
            for side in (slice(None), slice(None, None, -1)):
                run = np.cumprod(bg[:, side], axis=1).astype(bool)
                keep[:, side][run] = 0
            keep = cv2.erode(keep, np.ones((1, 15), np.uint8))
            alpha = alpha * cv2.GaussianBlur(keep, (0, 0), 4)[..., None]
            t = np.round(np.arange(NS) - half + off[h]).astype(int) + A_OUT
            pano[:, t] = (alpha * strips[h] + (1 - alpha) * pano[:, t]).astype(np.uint8)
    # one full turn: the high-texture panel (barcode) reappears
    g = gray(pano).astype(np.float32)
    xs = np.flatnonzero(pw > 0)
    x0, x1 = xs[0], xs[-1]
    R = cv2.matchTemplate(g[:, x0 + 600:x1], g[:, x0 + 200:x0 + 400], cv2.TM_CCOEFF_NORMED)[0]
    period = int(np.argmax(R)) + 400
    print(f'one turn = {period} px (loop match {R.max():.2f}), seen {(x1 - x0) * 360 / period:.0f} deg')
    if x1 - (x0 + 150) < period:
        raise SystemExit('video does not cover a full turn')
    tex = cv2.resize(pano[:, x0 + 150:x0 + 150 + period], (A_OUT, H_OUT), interpolation=cv2.INTER_AREA)
    return even_brightness(tex), pano[:, x0:x1]


def lid_texture(frame_path, guess):
    im = cv2.imread(str(frame_path))
    px, py, pr = guess
    g = cv2.medianBlur(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), 5)
    c = cv2.HoughCircles(g, cv2.HOUGH_GRADIENT, 1.2, 10, param1=100, param2=25,
                         minRadius=int(pr * .8), maxRadius=int(pr * 1.2))
    cs = [cc for cc in (c[0] if c is not None else []) if math.hypot(cc[0] - px, cc[1] - py) < pr * .3]
    x, y, r = cs[0] if cs else (px, py, pr)
    r = int(r)
    crop = cv2.resize(im[int(y - r):int(y + r), int(x - r):int(x + r)], (512, 512))
    mask = np.zeros((512, 512), np.uint8)
    cv2.circle(mask, (256, 256), 255, 255, -1)
    crop = lid_brightness(crop)
    crop[mask == 0] = (200, 202, 206)
    return crop


def can_profile(R, H):
    """(z, r, v) rings bottom -> top of a slim drinks can: rounded heel, straight body, necked-in shoulder,
    rolled rim, then the rim's inner wall down to the recessed lid. v = label texture row (1 = top)."""
    rings = [(0.0, .84 * R), (.0015, .93 * R), (.004, .985 * R), (.007, R),          # heel
             (H - .013, R), (H - .010, .975 * R), (H - .0065, .91 * R),              # shoulder
             (H - .0035, .865 * R),                                                  # neck: narrowest
             (H - .002, .875 * R), (H - .0008, .9 * R), (H, .895 * R)]               # seamed rim flares out again
    rings = [(z, r, z / H) for z, r in rings]
    rings += [(H, .835 * R, 1.0), (H - .0035, .825 * R, 1.0)]                         # rim inner wall, down to lid
    bottom_inner = [(0.0, .80 * R, 0.0), (.003, .78 * R, 0.0)]                         # stand ring, up to the dome
    return rings, bottom_inner


def write_obj(out, radius, height, n=64):
    rings, bot = can_profile(radius, height)
    v, vt = [], []

    def band(prof):
        """quads between consecutive rings; vertices duplicated per ring so u can wrap 0..1"""
        base = len(v)
        for z, r, tv in prof:
            for i in range(n + 1):
                a = 2 * math.pi * i / n
                v.append((r * math.cos(a), r * math.sin(a), z))
                vt.append((i / n, tv))
        faces = []
        for k in range(len(prof) - 1):
            for i in range(n):
                p0 = base + k * (n + 1) + i + 1
                p1, p2, p3 = p0 + 1, p0 + 1 + (n + 1), p0 + (n + 1)
                faces.append(((p0, p0), (p1, p1), (p2, p2), (p3, p3)))
        return faces

    side = band(rings)
    side += [tuple(reversed(f)) for f in band(bot)]          # inner stand ring faces inwards
    caps = {}
    for name, z, rr, flip in (('bottom', bot[-1][0], bot[-1][1], True), ('top', rings[-1][0], rings[-1][1], False)):
        c0 = len(v) + 1
        v.append((0, 0, z)); vt.append((.5, .5))
        for i in range(n):
            a = 2 * math.pi * i / n
            v.append((rr * math.cos(a), rr * math.sin(a), z))
            # bottom viewed from below is mirrored in the photo -> flip u
            vt.append((.5 - .5 * math.cos(a) if flip else .5 + .5 * math.cos(a), .5 + .5 * math.sin(a)))
        tris = []
        for i in range(n):
            a_, b_ = c0 + 1 + i, c0 + 1 + (i + 1) % n
            tri = (c0, b_, a_) if flip else (c0, a_, b_)
            tris.append(tuple((k, k) for k in tri))
        caps[name] = tris
    with open(out / 'can.mtl', 'w') as fh:
        for name in ('label', 'top', 'bottom'):
            fh.write(f'newmtl {name}\nKd 1 1 1\nKs 1 1 1\nNs 400\nPr 0.12\nPm {0.05 if name == "label" else 0.9}\nmap_Kd {name}.png\n\n')
    with open(out / 'can.obj', 'w') as fh:
        fh.write('# can asset unwrapped from video (meters, Z up, base at z=0)\nmtllib can.mtl\n')
        fh.writelines(f'v {x:.6f} {y:.6f} {z:.6f}\n' for x, y, z in v)
        fh.writelines(f'vt {a:.5f} {b:.5f}\n' for a, b in vt)
        for name, faces in (('label', side), ('top', caps['top']), ('bottom', caps['bottom'])):
            fh.write(f'g {name}\nusemtl {name}\n')
            fh.writelines('f ' + ' '.join(f'{a}/{b}' for a, b in face) + '\n' for face in faces)
    return v, vt, side, caps


def write_usda(out, radius, height, mass, v, vt, side, caps):
    def mesh(name, faces, tex, metallic):
        idx = [a - 1 for face in faces for a, _ in face]
        st = [vt[b - 1] for face in faces for _, b in face]
        return f'''
        def Mesh "{name}" (prepend apiSchemas = ["MaterialBindingAPI"])
        {{
            point3f[] points = [{', '.join(f'({x:.6f}, {y:.6f}, {z:.6f})' for x, y, z in v)}]
            int[] faceVertexCounts = [{', '.join(str(len(f)) for f in faces)}]
            int[] faceVertexIndices = [{', '.join(map(str, idx))}]
            texCoord2f[] primvars:st = [{', '.join(f'({a:.5f}, {b:.5f})' for a, b in st)}] (interpolation = "faceVarying")
            uniform token subdivisionScheme = "none"
            rel material:binding = </Can/Looks/{name}>
        }}''', f'''
        def Material "{name}" {{
            token outputs:surface.connect = </Can/Looks/{name}/Surface.outputs:surface>
            def Shader "Surface" {{
                uniform token info:id = "UsdPreviewSurface"
                color3f inputs:diffuseColor.connect = </Can/Looks/{name}/Tex.outputs:rgb>
                float inputs:metallic = {metallic}
                float inputs:roughness = {0.12 if name == 'Label' else 0.2}
                float inputs:clearcoat = 1
                float inputs:clearcoatRoughness = 0.05
                token outputs:surface
            }}
            def Shader "St" {{
                uniform token info:id = "UsdPrimvarReader_float2"
                token inputs:varname = "st"
                float2 outputs:result
            }}
            def Shader "Tex" {{
                uniform token info:id = "UsdUVTexture"
                asset inputs:file = @./{tex}.png@
                float2 inputs:st.connect = </Can/Looks/{name}/St.outputs:result>
                float3 outputs:rgb
            }}
        }}'''
    parts = [mesh(n, f, t, m) for n, f, t, m in
             (('Label', side, 'label', .05), ('Top', caps['top'], 'top', .8), ('Bottom', caps['bottom'], 'bottom', .8))]
    meshes = [p[0] for p in parts]
    mats = [p[1] for p in parts]
    (out / 'can.usda').write_text(f'''#usda 1.0
(
    defaultPrim = "Can"
    metersPerUnit = 1
    upAxis = "Z"
)

def Xform "Can" (prepend apiSchemas = ["PhysicsRigidBodyAPI", "PhysicsMassAPI"])
{{
    float physics:mass = {mass}
    def Cylinder "Collision" (prepend apiSchemas = ["PhysicsCollisionAPI"])
    {{
        uniform token axis = "Z"
        double radius = {radius}
        double height = {height}
        uniform token purpose = "guide"
        double3 xformOp:translate = (0, 0, {height / 2})
        uniform token[] xformOpOrder = ["xformOp:translate"]
    }}
    def Scope "Visual"
    {{
{''.join(meshes)}
    }}
    def Scope "Looks"
    {{
{''.join(mats)}
    }}
}}
''')


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('video', type=Path)
    p.add_argument('out', type=Path)
    p.add_argument('--bottom', required=True, help='FRAME:cx,cy,r  (15 fps frame number, lid circle guess in px)')
    p.add_argument('--top', required=True, help='FRAME:cx,cy,r')
    p.add_argument('--hero', type=lambda v: tuple(map(int, v.split('-'))),
                   help='FIRST-LAST frames where the main logo faces the camera (sharpest one is used)')
    p.add_argument('--logo', type=Path, help='clean wordmark PNG with alpha, drawn white over the blurred one')
    p.add_argument('--radius', type=float, default=0.0265, help='m (250 ml slim can)')
    p.add_argument('--height', type=float, default=0.134, help='m')
    p.add_argument('--mass', type=float, default=0.012, help='kg (empty can)')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory() as tmp:
        subprocess.run(['ffmpeg', '-v', 'error', '-i', str(a.video), '-vf', 'fps=15', f'{tmp}/f_%03d.jpg'], check=True)
        frames = sorted(Path(tmp).glob('f_*.jpg'))
        tex, pano = label_texture(frames, a.hero)
        if a.logo:
            asp = (A_OUT / (2 * math.pi * a.radius)) / (H_OUT / a.height)
            tex = paste_logo(tex, a.logo, px_aspect=asp)                                   # front wordmark
            tex = paste_logo(tex, a.logo, (0.34, 0.59, 0.07, 0.25), asp, roll=A_OUT // 2)  # small one on the back
        tex = paste_barcode(tex)
        # bare aluminium where the paint stops: neck-to-rim at the top, heel at the bottom (soft edge)
        rows = np.arange(H_OUT)[:, None, None].astype(np.float32)
        top_px = H_OUT * .004 / a.height
        bot_px = H_OUT * (1 - .003 / a.height)
        alu = np.clip(np.maximum(top_px - rows, rows - bot_px) / 2 + .5, 0, 1)
        tex = (alu * np.array([200, 202, 206]) + (1 - alu) * tex).astype(np.uint8)
        cv2.imwrite(str(a.out / 'label.png'), tex)
        cv2.imwrite(str(a.out / 'panorama.jpg'), pano)
        for name, spec in (('bottom', a.bottom), ('top', a.top)):
            fr, guess = spec.split(':')
            cv2.imwrite(str(a.out / f'{name}.png'),
                        lid_texture(Path(tmp) / f'f_{int(fr):03d}.jpg', [float(s) for s in guess.split(',')]))
    v, vt, side, caps = write_obj(a.out, a.radius, a.height)
    write_usda(a.out, a.radius, a.height, a.mass, v, vt, side, caps)
    print('wrote', *sorted(f.name for f in a.out.iterdir()))


if __name__ == '__main__':
    main()
