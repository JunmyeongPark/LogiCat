"""Collect every range-test frame into dataset/: one CSV row per frame (image, arm pose, distance, native / 2x result)
plus a copy of the colour image named <label>_<stamp>.jpg. Distances of frames where nothing was read are estimates."""
import csv, os, shutil
# label -> (camera->tag distance m, how it was obtained, tag visibility note) for frames where no detection gives it
EST = {
    'up_fwd4': (0.72, 'est: previous stop -0.1 m', 'tag at bottom edge, behind the gripper base'),
    'bl_back2': (1.03, 'est: previous stop +0.2 m', 'tag touches the top edge'),
    'bl_back3': (1.22, 'est: previous stop +0.2 m', 'tag above the frame'),
    'far_up0': (2.27, 'same spot as rng_up0', 'tag in view, small'),
    'rng_up2': (1.84, 'est: between rng_up1 and rng_up3', 'tag in view, small'),
    'rng_look0': (2.27, 'same stop, up pose', 'tag above the frame'), 'rng_look1': (2.03, 'same stop, up pose', 'tag above the frame'),
    'rng_look2': (1.84, 'same stop, up pose', 'tag above the frame'), 'rng_look3': (1.65, 'same stop, up pose', 'tag above the frame'),
    'app_look0': (1.61, 'same stop, up pose', 'tag above the frame'), 'app_look1': (1.43, 'same stop, up pose', 'tag above the frame'),
    'app_look2': (1.24, 'same stop, up pose', 'tag above the frame'), 'app_look3': (1.06, 'same stop, up pose', 'tag above the frame'),
}
OUT_OF_VIEW = ('rng_up4', 'rng_up5', 'rng_up6', 'rng_up7', 'rng_up8', 'rng_look4', 'rng_look5', 'rng_look6', 'rng_look7', 'rng_look8',
               'up_s00')  # tag outside the unmasked left half (robot not steered to it)
rows, seen = [], set()
for r in csv.DictReader(open('range_raw.csv')):
    if r['dir'] in seen: continue
    seen.add(r['dir'])
    if r['native'] != 'none': dist, src, note = r['native_range'], 'PnP native', 'read'
    elif r['x2'] != 'none': dist, src, note = r['x2_range'], 'PnP 2x', 'read only with 2x'
    elif r['label'] in EST: dist, src, note = *map(str, EST[r['label']][:2]), EST[r['label']][2]
    elif r['label'] in OUT_OF_VIEW or r['label'] == 'bl_back0': dist, src, note = '', '', 'tag outside the left (unmasked) half'
    else: dist, src, note = '', '', ''
    img = f"images/{r['label']}_{r['dir']}.jpg"
    shutil.copy(f"2026-12-09/{r['dir']}/color.jpg", 'dataset/' + img)
    rows.append(dict(image=img, raw_dir=f"2026-12-09/{r['dir']}", label=r['label'], pose='bin_look_pose [0,-1.0,0.7,0.3]' if r['pose'] == 'look' else 'wrist up [0,-1.0,0.7,-0.15]',
                     distance_m=dist, distance_source=src, native_read=r['native'] != 'none', native_px=r['native_px'],
                     x2_read=r['x2'] != 'none', x2_px=r['x2_px'], note=note))
with open('dataset/range_frames.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
assert len(rows) == len(os.listdir('dataset/images')), 'image count mismatch'
print(len(rows), 'frames')
