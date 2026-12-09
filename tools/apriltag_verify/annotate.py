"""Add arm joints (commanded and measured) and camera pose (URDF and per-frame floor fit) to the dataset CSVs."""
import csv
from cam_pose import JOINTS, urdf_camera, floor_camera
OBSERVE = dict(cmd=[0.0, -0.446, -1.072, 1.985], meas=[0.0, -0.4449, -1.0615, 1.9878])  # bringup pose
URDF = {p: urdf_camera(p) for p in ('look', 'up')}
NAME = {'look': 'bin_look_pose', 'up': 'wrist_up', 'observe': 'bringup_observe'}

def pose_of(label, pitch):
    if label.startswith(('half_', 'binlook_', 'bl_', 'stop_bl_')) or 'look' in label: return 'look'
    if label.startswith(('up_', 'rng_up', 'app_up', 'far_up', 'stop_up_')): return 'up'
    if pitch is None: return ''
    return min((abs(pitch - 36), 'look'), (abs(pitch - 10), 'up'), (abs(pitch - 57), 'observe'))[1]  # unlabelled: by floor pitch

for fn in ('dataset/range_frames.csv', 'dataset/tape_frames.csv'):
    rows = list(csv.DictReader(open(fn)))
    for r in rows:
        f = floor_camera(r['raw_dir'])
        p = pose_of(r['label'], f and f['floor_pitch_down_deg'])
        j = JOINTS.get(p) or (OBSERVE if p == 'observe' else None)
        r['pose'] = NAME.get(p, '') + (' (pose from floor pitch)' if r['label'] == 'unlabelled' and p else '')
        for i in range(4):
            r[f'j{i+1}_cmd_rad'] = j['cmd'][i] if j else ''
            r[f'j{i+1}_meas_rad'] = j['meas'][i] if j else ''
        u = URDF.get(p)
        r['cam_height_urdf_m'] = round(u['cam_z'], 4) if u else ''
        r['cam_pitch_down_urdf_deg'] = round(u['pitch_down_deg'], 2) if u else ''
        r['cam_height_floor_m'] = round(f['floor_height_m'], 4) if f else ''
        r['cam_pitch_down_floor_deg'] = round(f['floor_pitch_down_deg'], 2) if f else ''
        r['floor_inlier_ratio'] = round(f['floor_inlier_ratio'], 2) if f else ''
    keys = list(rows[0]); keys.remove('pose'); keys.insert(3, 'pose')
    with open(fn, 'w', newline='') as fo:
        w = csv.DictWriter(fo, fieldnames=keys); w.writeheader(); w.writerows(rows)
    print(fn, len(rows))
