"""Crumple our coke can by following the crumpled-coke-cans set (Blender, headless).
cup_low.004 = undeformed can, other cup_low.* = crumpled versions with identical topology/vertex order,
so it works as a cage: bind our mesh to the rest cage, then move the cage vertices to each crumpled shape.
The cage is scaled per axis to our can (53 x 133 mm) and Catmull-Clark smoothed once (same for rest and
targets, so correspondence holds) to remove the faceting of the 704-vertex cage.
Usage: blender -b --python crumple_deform.py -- <coke_geo.usd> <cola's.fbx> <out_dir>
Writes <out_dir>/crumple_<tag>.npz (mm) for tag in rest, c0..c5."""
import bpy, bmesh, collections, sys, numpy as np

geo_usd, fbx, out_dir = sys.argv[sys.argv.index('--') + 1:]
import os
SUBDIV, CAGE_SUB = 2, int(os.environ.get('CAGE_SUB', 1))   # 0 = raw cage (sharp but faceted)
# (tag, [(cup, weight), ...]) ordered by severity; c4 = halfway between crushed and flat
TARGETS = [('rest', [('cup_low.004', 1)]), ('c0', [('cup_low.004', 1)]), ('c1', [('cup_low.001', 1)]),
           ('c2', [('cup_low', 1)]), ('c3', [('cup_low.003', 1)]),
           ('c4', [('cup_low', .5), ('cup_low.002', .5)]), ('c5', [('cup_low.002', 1)])]

bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.usd_import(filepath=geo_usd)
ours = {o.name: o for o in bpy.data.objects if o.type == 'MESH' and o.name in ('geo', 'tab', 'score')}
bpy.ops.import_scene.fbx(filepath=fbx)
cups = {o.name: o for o in bpy.data.objects if o.name.startswith('cup_low')}


def local(o):
    return np.array([v.co[:] for v in o.data.vertices])


rest_v = local(cups['cup_low.004'])
mn, mx = rest_v.min(0), rest_v.max(0)
ctr = np.array([(mn[0] + mx[0]) / 2, (mn[1] + mx[1]) / 2, mn[2]])
up = int(np.argmax(mx - mn))          # FBX local frame may be Y-up: use the long axis as height
scale = np.full(3, 0.053 / np.delete(mx - mn, up).mean())
scale[up] = 0.133 / (mx - mn)[up]


def to_ours(v):
    p = (v - ctr) * scale
    if up != 2:
        p = p[:, [i for i in range(3) if i != up] + [up]]
    return p


cage = cups['cup_low.004'].copy()
cage.data = cups['cup_low.004'].data.copy()
bpy.context.scene.collection.objects.link(cage)
cage.parent = None
cage.matrix_world.identity()
cage.data.vertices.foreach_set('co', to_ours(rest_v).ravel())
cage.data.update()
if CAGE_SUB:
    cage.modifiers.new('sub', 'SUBSURF').levels = CAGE_SUB

for o in (ours['geo'], ours['tab'], ours['score']):     # geo first: tab/score follow the deformed body
    o.parent = None
    if o.name == 'geo':
        # wall quads are ~20 mm tall: cut vertical edges to ~5 mm (= ring spacing) so creases can be resolved
        bm = bmesh.new()
        bm.from_mesh(o.data)
        groups = collections.defaultdict(list)
        for e in bm.edges:
            dz = abs(e.verts[0].co.z - e.verts[1].co.z)
            n = int(dz / 0.005)
            if n >= 1 and dz > 2 * (e.verts[0].co.xy - e.verts[1].co.xy).length:
                groups[n].append(e)
        for n, es in groups.items():
            bmesh.ops.subdivide_edges(bm, edges=es, cuts=n, use_grid_fill=True)
        bm.to_mesh(o.data)
        bm.free()
        m = o.modifiers.new('sub', 'SUBSURF')
        m.subdivision_type = 'SIMPLE'
        m.levels = SUBDIV
    sd = o.modifiers.new('sd', 'SURFACE_DEFORM')
    sd.target = cage if o.name == 'geo' else ours['geo']   # tab sits <1 mm above the lid
    with bpy.context.temp_override(object=o, active_object=o):
        bpy.ops.object.surfacedeform_bind(modifier='sd')
    assert sd.is_bound, o.name

for tag, mix in TARGETS:
    cage.data.vertices.foreach_set('co', to_ours(sum(w * local(cups[n]) for n, w in mix)).ravel())
    cage.data.update()
    dg = bpy.context.evaluated_depsgraph_get()
    dg.update()
    d = {}
    for k, o in ours.items():
        me = o.evaluated_get(dg).to_mesh()
        M = np.array(o.matrix_world)
        v = np.array([x.co[:] for x in me.vertices])
        d[k + '__v'] = (np.c_[v, np.ones(len(v))] @ M.T)[:, :3] * 1000
        d[k + '__cnt'] = np.array([p.loop_total for p in me.polygons])
        d[k + '__idx'] = np.array([l.vertex_index for l in me.loops])
        n = np.array([c.vector[:] for c in me.corner_normals])
        d[k + '__n'] = n / np.linalg.norm(n, axis=1, keepdims=True)
        if me.uv_layers:
            d[k + '__uv'] = np.array([l.uv[:] for l in me.uv_layers.active.data])
        o.evaluated_get(dg).to_mesh_clear()
    d['cage__v'] = np.array([v.co[:] for v in cage.data.vertices]) * 1000      # base cage (no subsurf), mm
    d['cage__faces'] = np.array([list(p.vertices) + [-1] * (4 - len(p.vertices)) for p in cage.data.polygons])  # tri padded -1
    np.savez(f'{out_dir}/crumple_{tag}' + ('' if CAGE_SUB else '_raw') + '.npz', **d)
    print('DONE', tag, 'geo verts', len(d['geo__v']), 'bbox mm', np.round(d['geo__v'].max(0) - d['geo__v'].min(0), 1))
