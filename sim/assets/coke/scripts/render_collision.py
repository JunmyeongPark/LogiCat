"""Show each asset's collision mesh over the textured can (Blender EEVEE).
Collision hull = translucent green + green wire edges. Two rows: front view and top view.
Usage: blender -b --python render_collision.py -- a.usda b.usda ... out.png"""
import bpy, sys
from mathutils import Vector

files, out = sys.argv[sys.argv.index('--') + 1:-1], sys.argv[-1]
HDRI = '/home/pa2/HDRI/HDRI_out/class_room_03/pano_lampfix.exr'
GAP = 0.09
bpy.ops.wm.read_factory_settings(use_empty=True)
sc = bpy.context.scene

glass = bpy.data.materials.new('hull')
glass.use_nodes = True
nt = glass.node_tree
bsdf = nt.nodes['Principled BSDF']
bsdf.inputs['Base Color'].default_value = (0.1, 1.0, 0.2, 1)
bsdf.inputs['Alpha'].default_value = 0.25
bsdf.inputs['Emission Color'].default_value = (0.1, 1.0, 0.2, 1)
bsdf.inputs['Emission Strength'].default_value = 0.3
glass.surface_render_method = 'BLENDED'
wire = bpy.data.materials.new('wire')
wire.use_nodes = True
wn = wire.node_tree.nodes['Principled BSDF']
wn.inputs['Base Color'].default_value = (0, 0.6, 0.05, 1)
wn.inputs['Emission Color'].default_value = (0.1, 1.0, 0.2, 1)
wn.inputs['Emission Strength'].default_value = 2.0

for i, f in enumerate(files):
    before = set(bpy.data.objects)
    bpy.ops.wm.usd_import(filepath=f, import_guide=True)   # collision has purpose=guide
    for o in set(bpy.data.objects) - before:
        if o.parent is None:
            o.location.x += i * GAP
        if o.name.startswith('collision') and o.type == 'MESH':
            o.hide_render = False
            o.data.materials.clear()
            o.data.materials.append(glass)
            w = o.copy()
            w.data = o.data.copy()
            sc.collection.objects.link(w)
            w.data.materials.clear()
            w.data.materials.append(wire)
            m = w.modifiers.new('wf', 'WIREFRAME')
            m.thickness = 0.0002
            m.use_replace = True
            m.use_even_offset = False   # hull has sliver triangles; even offset blows them up

w = bpy.data.worlds.new('w')
sc.world = w
w.use_nodes = True
env = w.node_tree.nodes.new('ShaderNodeTexEnvironment')
env.image = bpy.data.images.load(HDRI)
w.node_tree.links.new(env.outputs['Color'], w.node_tree.nodes['Background'].inputs['Color'])
sc.render.engine = 'BLENDER_EEVEE'
sc.render.resolution_x, sc.render.resolution_y = 300 * len(files), 420
cam = bpy.data.objects.new('c', bpy.data.cameras.new('c'))
sc.collection.objects.link(cam)
sc.camera = cam
cam.data.type = 'ORTHO'
cam.data.ortho_scale = GAP * len(files) + 0.04
for view, off, look_z in (('front', Vector((0, -1, 0.25)), 0.07), ('top', Vector((0, -0.05, 1)), 0.05)):
    t = Vector((GAP * (len(files) - 1) / 2, 0, look_z))
    cam.location = t + off
    cam.rotation_euler = (t - cam.location).to_track_quat('-Z', 'Y').to_euler()
    sc.render.filepath = out.replace('.png', f'_{view}.png')
    bpy.ops.render.render(write_still=True)
