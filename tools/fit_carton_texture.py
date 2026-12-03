#!/usr/bin/env python3
"""Fit a sibling carton's face textures to an existing carton shape (keeps the shape's OBJ/MTL/USDA as they are).

The chocoemon shape has two pressed corners whose cut width follows chocoemon's brown strip at each height. A
sibling (matcha-emong) has its own corner strip at a different width, so on that shape its strip shows ragged at the
cut. Per texture row this moves the sibling's strip to sit right next to the shape's cut: the strip keeps its own
width, the artwork beside it is resampled into the remaining width. Front/back: strip at the right edge (cut there
from the next side wall); sides: strip at the left edge.

    python3 tools/fit_carton_texture.py sim/assets/chocoemon sim/assets/matchaemon --strip-hue 36 50
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import carton_asset_from_video as cav  # noqa: E402

# face -> (side wall whose strip sets the cut, strip edge of this face)
FACES = {'front': ('side_text', 'right'), 'side_text': ('side_text', 'left'),
         'back': ('side_barcode', 'right'), 'side_barcode': ('side_barcode', 'left')}


def band_width_px(img, edge, hue):
    """median width (px) of the sibling's strip colour from the given edge"""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = (hsv[..., 0] >= hue[0]) & (hsv[..., 0] <= hue[1]) & (hsv[..., 1] > 80) & (hsv[..., 2] < 140)
    if edge == 'right':
        m = m[:, ::-1]
    lim = int(1.2 * cav.PX_PER_CM)
    m = cv2.morphologyEx(m[:, :lim].astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 9), np.uint8)) > 0
    w = [lim - np.argmax(r[::-1]) if r.any() else 0 for r in m[60:-60]]
    return int(np.median(w))


def remap_row(row, band, cut, edge):
    """row with the strip (band px at the edge) moved inward so it starts right at cut px from the edge"""
    w = len(row)
    if edge == 'right':
        return remap_row(row[::-1], band, cut, 'left')[::-1]
    new_band = min(w - 2, cut + band)
    out = np.empty_like(row)
    xs = np.linspace(0, band - 1, new_band)                 # strip stretched over cut + its own width
    out[:new_band] = [row[int(round(x))] for x in xs]
    xs = np.linspace(band, w - 1, w - new_band)             # artwork squeezed into the rest
    out[new_band:] = [row[int(round(x))] for x in xs]
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('shape', type=Path, help='carton asset whose shape is used (e.g. sim/assets/chocoemon)')
    ap.add_argument('sibling', type=Path, help='asset folder with the sibling face textures (edited in place)')
    ap.add_argument('--strip-hue', type=int, nargs=2, required=True, help='hue range of the sibling corner strip')
    a = ap.parse_args()
    widths = {k: cav.strip_width(a.shape / f'{k}.png') for k in ('side_text', 'side_barcode')}  # cm, row 0 = top
    for face, (side, edge) in FACES.items():
        p = a.sibling / f'{face}.png'
        img = cv2.imread(str(p))
        band = band_width_px(img, edge, a.strip_hue)
        w_cm = np.interp(np.arange(img.shape[0]), np.linspace(0, img.shape[0] - 1, len(widths[side])), widths[side])
        cut = np.round(w_cm * (cav.CHAMFER_FRONT if edge == 'right' else 1.0) * cav.PX_PER_CM).astype(int)
        out = np.stack([remap_row(img[r], band, cut[r], edge) for r in range(img.shape[0])])
        cv2.imwrite(str(p), out)
        print(f'{face}: strip {band / cav.PX_PER_CM:.2f} cm at {edge}, cut {cut.min() / cav.PX_PER_CM:.2f}-'
              f'{cut.max() / cav.PX_PER_CM:.2f} cm')


if __name__ == '__main__':
    main()
