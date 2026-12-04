#!/usr/bin/env python3
"""스캔 GLB에서 바닥 면만 골라 위에서 본 정사영 사진(floor.jpg)으로 굽는다.

scan_to_isaac.py와 같은 좌표(Z-up, 바닥 z=0, 울타리 중심 원점)를 쓴다.
구멍은 가장 가까운 색으로 메운다.
"""
import argparse
from pathlib import Path

import numpy as np
import trimesh
from PIL import Image
from scipy import ndimage

ROOT = Path(__file__).resolve().parent.parent


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('glb', type=Path)
    ap.add_argument('--min', type=float, nargs=2, required=True)
    ap.add_argument('--max', type=float, nargs=2, required=True)
    ap.add_argument('--yaw', type=float, default=0.0, help='울타리를 축에 맞추는 회전(도)')
    ap.add_argument('--px', type=float, default=0.002, help='m per pixel')
    ap.add_argument('--out', type=Path, default=ROOT / 'sim/assets/arena_clean/floor.jpg')
    a = ap.parse_args()

    m = trimesh.load(a.glb).to_geometry()
    v = m.vertices
    v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)
    v[:, 2] -= np.percentile(v[:, 2], 10)
    low = v[np.abs(v[:, 2]) < 0.02]
    v[:, :2] -= np.median(low[:, :2], 0)
    t = np.radians(a.yaw)
    v[:, :2] = v[:, :2] @ np.array([[np.cos(t), np.sin(t)], [-np.sin(t), np.cos(t)]])

    tex = np.asarray(m.visual.material.baseColorTexture)[..., :3]
    th, tw = tex.shape[:2]
    keep = np.all(np.abs(v[m.faces][..., 2]) < 0.03, axis=1)
    faces = m.faces[keep]
    sub = trimesh.Trimesh(v, faces, process=False)
    n = int(sub.area / a.px ** 2 * 3)
    pts, fi = trimesh.sample.sample_surface(sub, n, seed=0)
    bary = trimesh.triangles.points_to_barycentric(sub.triangles[fi], pts)
    uv = (m.visual.uv[faces[fi]] * bary[..., None]).sum(1)
    col = tex[np.clip(((1 - uv[:, 1]) * th).astype(int), 0, th - 1), np.clip((uv[:, 0] * tw).astype(int), 0, tw - 1)]

    lo, hi = np.array(a.min), np.array(a.max)
    W, H = np.ceil((hi - lo) / a.px).astype(int)
    ij = ((pts[:, :2] - lo) / a.px).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < W) & (ij[:, 1] >= 0) & (ij[:, 1] < H)
    img = np.zeros((H, W, 3), np.uint8)
    have = np.zeros((H, W), bool)
    c = col.astype(int)
    blue = (c[:, 2] > c[:, 0] + 40) & (c[:, 2] > c[:, 1] + 20)  # 기둥 밑동은 버리고 주변 바닥으로 메운다
    ok &= ~blue
    img[ij[ok, 1], ij[ok, 0]] = col[ok]
    have[ij[ok, 1], ij[ok, 0]] = True
    _, (iy, ix) = ndimage.distance_transform_edt(~have, return_indices=True)
    img = img[iy, ix][::-1]  # 이미지 위쪽 = +y
    a.out.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(img).save(a.out, quality=90)
    print(a.out, W, H, f'채움 {have.mean():.0%}', '평균색', (img.reshape(-1, 3).mean(0) / 255).round(3))


if __name__ == '__main__':
    main()
