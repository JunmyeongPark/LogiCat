"""Camera pose per arm pose (URDF/TF) and per frame (floor plane fitted in the saved depth).
URDF: tf_binlook.json was dumped from the live TF in bin_look_pose; the raised-wrist pose is derived by turning
link5 about its joint4 y axis by the measured joint4 difference (joint2/3 differ by < 0.014 rad, ignored)."""
import json, os, cv2, numpy as np
from scipy.spatial.transform import Rotation as R

JOINTS = {  # commanded / measured at arrival (/joint_states, rad) for joint1..4
    'look': dict(cmd=[0.0, -1.0, 0.7, 0.3], meas=[-0.0031, -0.9956, 0.7148, 0.3050]),
    'up': dict(cmd=[0.0, -1.0, 0.7, -0.15], meas=[-0.0031, -0.9971, 0.7286, -0.1460]),
}

def _m(t):
    m = np.eye(4); m[:3, :3] = R.from_quat(t['q']).as_matrix(); m[:3, 3] = t['p']; return m

def urdf_camera(pose):
    T = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'tf_binlook.json')))
    l5, cam = _m(T['link5']), _m(T['camera_color_optical_frame'])
    if pose == 'up':
        d = JOINTS['up']['meas'][3] - JOINTS['look']['meas'][3]
        ry = np.eye(4); ry[:3, :3] = R.from_euler('y', d).as_matrix()
        cam = l5 @ ry @ np.linalg.inv(l5) @ cam
    z = cam[:3, 2]  # optical axis in base_footprint
    return dict(cam_x=cam[0, 3], cam_y=cam[1, 3], cam_z=cam[2, 3], pitch_down_deg=np.degrees(np.arcsin(-z[2])))

def floor_camera(d, seed=0):
    """RANSAC floor plane in the camera frame from depth.png (mm) -> camera height and optical-axis depression."""
    dep = cv2.imread(d + '/depth.png', -1).astype(float) / 1000; K = np.loadtxt(d + '/K.txt').reshape(3, 3)
    v, u = np.mgrid[0:dep.shape[0]:4, 0:dep.shape[1]:4]; z = dep[v, u]
    keep = (z > 0.15) & (z < 3.0) & ~((u > 150) & (u < 430) & (v > 230))  # drop the gripper block at bottom centre
    u, v, z = u[keep], v[keep], z[keep]
    P = np.c_[(u - K[0, 2]) / K[0, 0] * z, (v - K[1, 2]) / K[1, 1] * z, z]
    if len(P) < 300: return None
    rng = np.random.default_rng(seed); best = (0, None)
    for _ in range(400):
        a, b, c = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(b - a, c - a); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        n /= nn; n = -n if n[1] > 0 else n  # floor normal points up = -y (camera y is down)
        h = -n @ a
        if not (0.15 < h < 0.7) or n[1] > -0.5: continue  # camera above floor, normal mostly along -y
        cnt = np.sum(np.abs(P @ n + h) < 0.01)
        if cnt > best[0]: best = (cnt, (n, h))
    if best[1] is None: return None
    n, h = best[1]; inl = P[np.abs(P @ n + h) < 0.01]
    c = inl.mean(0); _, _, vt = np.linalg.svd(inl - c); n = vt[2]; n = -n if n[1] > 0 else n; h = -n @ c
    return dict(floor_height_m=h, floor_pitch_down_deg=np.degrees(np.arcsin(-n[2])), floor_inlier_ratio=best[0] / len(P))

if __name__ == '__main__':
    for p in ('look', 'up'): print(p, {k: round(float(v), 4) for k, v in urdf_camera(p).items()})
    import sys
    for d in sys.argv[1:]: print(d, floor_camera(d))
