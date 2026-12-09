"""Add the remaining /detect captures (tape-measure accuracy tests and early checks) to dataset/: match each capture dir
to a results.csv row by header stamp; rows give the tape truth (body-centre frame) and the detection."""
import csv, glob, os, shutil
used = {r['raw_dir'].split('/')[-1] for r in csv.DictReader(open('dataset/range_frames.csv'))}
res = [r for r in csv.DictReader(open('results.csv'))]
out = []
for d in sorted(glob.glob('2026-12-09/17*/')):
    name = os.path.basename(d[:-1])
    if name in used: continue
    st = float(name.replace('_', '.'))
    m = min(res, key=lambda r: abs(float(r['stamp']) - st)) if res else None
    m = m if m and abs(float(m['stamp']) - st) < 1.0 else None
    label = m['label'] if m else 'unlabelled'
    img = f"images/{label}_{name}.jpg"; shutil.copy(d + 'color.jpg', 'dataset/' + img)
    out.append(dict(image=img, raw_dir=d[:-1], label=label, tag_id=m['tag_id'] if m else '',
                    tape_x_body=m['tape_x'] if m else '', tape_y_body=m['tape_y'] if m else '',
                    base_x=m['base_x'] if m else '', base_y=m['base_y'] if m else '', base_z=m['base_z'] if m else '',
                    err_xy_m=m['err_xy'] if m else '', z_err_m=m['z_err'] if m else '', cam_range_m=m['dist'] if m else ''))
with open('dataset/tape_frames.csv', 'w', newline='') as f:
    w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
print(len(out), 'frames,', sum(o['label'] == 'unlabelled' for o in out), 'unlabelled')
