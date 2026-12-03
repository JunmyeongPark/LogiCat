"""arena_scan.usdc를 Isaac Sim에 올려 충돌(상자 낙하)과 렌더(위·로봇 높이 시점)를 확인한다."""
import argparse
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--out', type=Path, required=True)
ap.add_argument('--usd', type=Path, default=Path(__file__).resolve().parent / 'assets/arena_scan/arena_scan.usdc')
args = ap.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
import numpy as np
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from PIL import Image
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.Scene.Define(stage, '/physicsScene').CreateGravityMagnitudeAttr(9.81)
stage.DefinePrim('/World/Arena').GetReferences().AddReference(str(args.usd.resolve()))
UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(1000)
box = UsdGeom.Cube.Define(stage, '/World/Box')
box.CreateSizeAttr(0.1)
box.AddTranslateOp().Set(Gf.Vec3d(0, 0, 0.5))
UsdPhysics.CollisionAPI.Apply(box.GetPrim())
UsdPhysics.RigidBodyAPI.Apply(box.GetPrim())

tl = omni.timeline.get_timeline_interface()
tl.play()
for _ in range(240):
    app.update()
z = omni.usd.get_world_transform_matrix(box.GetPrim()).ExtractTranslation()[2]
print(f'BOX_Z {z:.3f}  (바닥 위에 멈추면 약 0.05)')

args.out.mkdir(parents=True, exist_ok=True)
for name, eye, target in [('top', (0, 0, 4.0), (0, 0.01, 0)), ('robot', (-0.7, -0.8, 0.25), (0.3, 0.4, 0.1))]:
    cam = rep.create.camera(position=eye, look_at=target, clipping_range=(0.01, 100))
    rp = rep.create.render_product(cam, (960, 720))
    ann = rep.AnnotatorRegistry.get_annotator('rgb')
    ann.attach(rp)
    for _ in range(30):
        rep.orchestrator.step(rt_subframes=4)
    Image.fromarray(np.asarray(ann.get_data())[..., :3]).save(args.out / f'{name}.png')
tl.stop()
app.close()
