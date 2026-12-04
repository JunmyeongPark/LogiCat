"""Write crumpled coke variants as <name>.usda + <name>_geo.usd (IsaacSim_venv python: pxr, numpy, scipy).
Look/physics are copied from the normal can's coke.usda; collision becomes the convex hull of the body.
Usage: python write_variants.py <work_dir> <out_dir> <npz_name>:<asset_name> ...
       e.g. crumple_t1_k:coke_3  -> reads <work_dir>/crumple_t1_k.npz, writes <out_dir>/coke_3.usda"""
import os, sys
import numpy as np
from scipy.spatial import ConvexHull
from pxr import Usd, UsdGeom, UsdPhysics, Sdf, Gf, Vt

W_DIR, OUT, *PAIRS = sys.argv[1:]
BASE = '/home/sjh/asset/modeling/coke.usda'
TEX = '/home/sjh/asset/modeling/coke/texture'
MM = 0.001


def set_mesh(m, v, cnt, idx, n=None, uv=None):
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy((v * MM).astype(np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(cnt.astype(np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx.astype(np.int32)))
    m.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    m.CreateExtentAttr([Gf.Vec3f(*(v.min(0) * MM).tolist()), Gf.Vec3f(*(v.max(0) * MM).tolist())])
    if n is not None:
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n.astype(np.float32)))
        m.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
    if uv is not None:
        UsdGeom.PrimvarsAPI(m).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                             UsdGeom.Tokens.faceVarying).Set(Vt.Vec2fArray.FromNumpy(uv.astype(np.float32)))


os.makedirs(OUT, exist_ok=True)
tex_rel = os.path.relpath(TEX, OUT)
for pair in PAIRS:
    src, name = pair.split(':')
    d = np.load(f'{W_DIR}/{src}.npz')
    z0 = min(d[k + '__v'][:, 2].min() for k in ('geo', 'tab', 'score'))   # lowest point on z = 0
    geo = Usd.Stage.CreateNew(f'{OUT}/{name}_geo.usd')
    UsdGeom.SetStageUpAxis(geo, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(geo, 1.0)
    root = UsdGeom.Xform.Define(geo, '/coke')
    geo.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root).SetKind('component')
    UsdGeom.Xform.Define(geo, '/coke/can')
    for k in ('geo', 'tab', 'score'):
        set_mesh(UsdGeom.Mesh.Define(geo, f'/coke/can/{k}'), d[k + '__v'] - [0, 0, z0], d[k + '__cnt'],
                 d[k + '__idx'], d[k + '__n'], d[k + '__uv'] if k + '__uv' in d else None)
    hv = d['geo__v'] - [0, 0, z0]
    hull = ConvexHull(hv)
    used, tri = np.unique(hull.simplices, return_inverse=True)
    set_mesh(UsdGeom.Mesh.Define(geo, '/coke/can/collision'), hv[used], np.full(len(hull.simplices), 3), tri.reshape(-1))
    geo.GetRootLayer().Save()

    lay = Sdf.Layer.CreateNew(f'{OUT}/{name}.usda')
    txt = Sdf.Layer.FindOrOpen(BASE).ExportToString().replace('@./coke/texture/', f'@./{tex_rel}/')
    lay.ImportFromString(txt)
    lay.subLayerPaths[:] = [f'./{name}_geo.usd']
    lay.Save()
    st = Usd.Stage.Open(lay)
    colp = st.GetPrimAtPath('/coke/can/collision')
    UsdPhysics.MeshCollisionAPI.Apply(colp).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
    lay.Save()
    print(name, 'size mm', np.round(hv.max(0) - hv.min(0), 1), 'type', colp.GetTypeName())
