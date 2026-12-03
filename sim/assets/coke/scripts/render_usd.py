"""Textured check render of coke USD assets side by side (Blender EEVEE, classroom HDRI).
Usage: blender -b --python render_usd.py -- a.usda b.usda ... out.png"""
import bpy, sys, math
from mathutils import Vector

files, out = sys.argv[sys.argv.index('--') + 1:-1], sys.argv[-1]
HDRI = '/home/pa2/HDRI/HDRI_out/class_room_03/pano_lampfix.exr'
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene
for i, f in enumerate(files):
    before = set(bpy.data.objects)
    bpy.ops.wm.usd_import(filepath=f)
    for o in set(bpy.data.objects) - before:
        if o.name.startswith('collision'):
            o.hide_render = True
        if o.parent is None:
            o.location.x += i * 0.09
w = bpy.data.worlds.new('w')
sc.world = w
w.use_nodes = True
nt = w.node_tree
env = nt.nodes.new('ShaderNodeTexEnvironment')
env.image = bpy.data.images.load(HDRI)
nt.links.new(env.outputs['Color'], nt.nodes['Background'].inputs['Color'])
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c'))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.type = 'ORTHO'
cam.data.ortho_scale = 0.09 * len(files) + 0.06
t = Vector((0.09 * (len(files) - 1) / 2, 0, 0.07))
cam.location = t + Vector((0, -1, 0.3))
cam.rotation_euler = (t - cam.location).to_track_quat('-Z', 'Y').to_euler()
sc.render.engine = 'BLENDER_EEVEE'
sc.render.film_transparent = False
sc.render.resolution_x, sc.render.resolution_y = 360 * len(files), 480
sc.render.filepath = out
bpy.ops.render.render(write_still=True)
