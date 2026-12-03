"""Quick shape check: render npz meshes side by side (Blender workbench).
Usage: blender -b --python render_npz.py -- a.npz b.npz ... out.png"""
import bpy, sys, numpy as np
from mathutils import Vector

files, out = sys.argv[sys.argv.index('--') + 1:-1], sys.argv[-1]
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
for i, f in enumerate(files):
    d = np.load(f)
    g = d['geo__v']
    c = np.r_[(g.min(0) + g.max(0))[:2] / 2, g[:, 2].min()]
    for k in ('geo', 'tab', 'score'):
        v = (d[k + '__v'] - c) / 1000
        cnt, idx = d[k + '__cnt'], d[k + '__idx']
        off = np.r_[0, np.cumsum(cnt)[:-1]]
        me = bpy.data.meshes.new(k)
        me.from_pydata(v.tolist(), [], [idx[o:o + n].tolist() for o, n in zip(off, cnt)])
        me.shade_smooth()
        ob = bpy.data.objects.new(k, me)
        ob.location.x = i * 0.13
        sc.collection.objects.link(ob)
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c'))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.type = 'ORTHO'
cam.data.ortho_scale = 0.13 * len(files) + 0.02
t = Vector((0.13 * (len(files) - 1) / 2, 0, 0.07))
cam.location = t + Vector((0, -1, 0.35))
cam.rotation_euler = (t - cam.location).to_track_quat('-Z', 'Y').to_euler()
sc.render.engine = 'BLENDER_WORKBENCH'
sc.display.shading.color_type = 'SINGLE'
sc.display.shading.single_color = (0.75, 0.75, 0.78)
sc.display.shading.show_cavity = True
sc.render.resolution_x, sc.render.resolution_y = 400 * len(files), 500
sc.render.filepath = out
bpy.ops.render.render(write_still=True)
