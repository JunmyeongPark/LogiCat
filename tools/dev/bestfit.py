"""Refine map->world (dx, dy, dyaw) to best fit the occupied cells to the true walls, then re-run eval_p3 with it."""
import json, math, sys, subprocess
from pathlib import Path
import numpy as np, yaml
sys.argv += []
mapy, tfj, usd_path = sys.argv[1:4]; usd = usd_path
exec(open(Path(__file__).with_name('eval_p3.py')).read().split("raw = open")[0].replace('meta = yaml.safe_load(open(sys.argv[1]))', 'meta = yaml.safe_load(open(mapy))').replace('T = json.load(open(sys.argv[2]))', 'T = json.load(open(tfj))').replace('usd = open(sys.argv[3]).read()', 'usd = open(usd).read()'))
raw = open(mapy.replace('.yaml', '.pgm'), 'rb').read(); parts = raw.split(maxsplit=4); w, h = int(parts[1]), int(parts[2])
img = np.frombuffer(parts[4][-w*h:], np.uint8).reshape(h, w); res, (ox, oy, _) = meta['resolution'], meta['origin']
rows, cols = np.nonzero(img == 0); mx = ox + (cols + .5) * res; my = oy + (h - 1 - rows + .5) * res
def dist(px, py, boxes):
    best = np.full(np.shape(px), np.inf)
    for _, cx, cy, sx, sy in boxes:
        best = np.minimum(best, np.hypot(np.maximum(np.abs(px-cx)-sx/2, 0), np.maximum(np.abs(py-cy)-sy/2, 0)))
    return best
def score(tx, ty, a):
    c, s = math.cos(a), math.sin(a); d = dist(tx + c*mx - s*my, ty + s*mx + c*my, visible); return np.mean(np.minimum(d, .2))
best = (score(T['tx'], T['ty'], T['yaw']), T['tx'], T['ty'], T['yaw'])
for step_xy, step_a, n in ((.02, math.radians(.5), 6), (.005, math.radians(.1), 5)):
    _, bx, by, ba = best
    for da in np.arange(-n, n+1) * step_a:
        for dx in np.arange(-n, n+1) * step_xy:
            for dy in np.arange(-n, n+1) * step_xy:
                sc = score(bx+dx, by+dy, ba+da)
                if sc < best[0]: best = (sc, bx+dx, by+dy, ba+da)
_, tx, ty, a = best
print(f'end-pose transform ({T["tx"]:.3f}, {T["ty"]:.3f}, {math.degrees(T["yaw"]):.2f} deg) -> best fit ({tx:.3f}, {ty:.3f}, {math.degrees(a):.2f} deg): '
      f'shift {math.hypot(tx-T["tx"], ty-T["ty"])*100:.1f} cm, {math.degrees(a-T["yaw"]):+.2f} deg')
out = tfj.replace('.json', '.bestfit.json'); json.dump({'tx': tx, 'ty': ty, 'yaw': a}, open(out, 'w'))
subprocess.run([sys.executable, str(Path(__file__).with_name('eval_p3.py')), mapy, out, usd_path])
