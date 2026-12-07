"""Whole-robot centre of mass from URDF inertials, for given joint positions. Frame: base_footprint."""
import sys, math
import numpy as np
import xml.etree.ElementTree as ET

def rpy_mat(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr], [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr], [-sp, cp*sr, cp*cr]])

def axis_rot(axis, a):
    k = np.array(axis) / np.linalg.norm(axis); K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a)*K + (1-math.cos(a))*K@K

def tf(xyz, R):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = xyz; return T

def com(urdf, q):
    r = ET.parse(urdf).getroot()
    joints = {j.find('child').get('link'): j for j in r.findall('joint')}
    cache = {}
    def world(link):
        if link in cache: return cache[link]
        if link not in joints: cache[link] = np.eye(4); return cache[link]
        j = joints[link]; o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        T = world(j.find('parent').get('link')) @ tf(xyz, rpy_mat(*rpy))
        name, typ = j.get('name'), j.get('type')
        if typ in ('revolute', 'continuous', 'prismatic'):
            ax = [float(v) for v in j.find('axis').get('xyz').split()]
            v = q.get(name, 0.0)
            T = T @ (tf([0, 0, 0], axis_rot(ax, v)) if typ != 'prismatic' else tf(np.array(ax)/np.linalg.norm(ax)*v, np.eye(3)))
        cache[link] = T; return T
    M, S, parts = 0.0, np.zeros(3), []
    for l in r.findall('link'):
        i = l.find('inertial')
        if i is None: continue
        m = float(i.find('mass').get('value')); o = i.find('origin')
        c = np.array([float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()])
        p = (world(l.get('name')) @ np.append(c, 1))[:3]
        M += m; S += m*p; parts.append((l.get('name'), m, p))
    return M, S/M, parts

if __name__ == '__main__':
    urdf = sys.argv[1]
    poses = {'zero (Isaac start now)': {}, 'real rest (OpenCR read)': dict(joint1=0.0353, joint2=-2.0862, joint3=1.5171, joint4=0.6865, gripper_left_joint=-0.010, gripper_right_joint=-0.010),
             'ready (hardware activation)': dict(joint1=0.0, joint2=-1.0, joint3=0.7, joint4=0.3)}
    for k, q in poses.items():
        M, c, parts = com(urdf, q)
        print(f'{k:28s} mass {M:.3f} kg  COM x {c[0]*1000:+6.1f} mm  y {c[1]*1000:+5.1f}  z {c[2]*1000:5.1f}  (wheel axle x=0, caster x=-177 mm)')
    M, c, parts = com(urdf, poses['real rest (OpenCR read)'])
    print('heaviest links (real rest):')
    for name, m, p in sorted(parts, key=lambda t: -t[1])[:10]:
        print(f'  {name:28s} {m:.3f} kg at x {p[0]*1000:+6.1f} mm')
