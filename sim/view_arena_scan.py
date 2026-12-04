"""주행 구역 장면을 Isaac Sim 창으로 열고 로봇과 소품(말차에몽·초코에몽·포켓몬 병)을 무작위로 놓는다.
F8: 충돌 형상 표시 켜기/끄기, F9: 장면(보이는 면) 숨기기/보이기, F10: 다시 무작위 배치."""
import argparse
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--usd', type=Path, default=Path(__file__).resolve().parent / 'assets/arena_clean/arena_clean.usda')
ap.add_argument('--layout', type=Path, default=Path(__file__).resolve().parent / 'assets/arena_clean/layout.yaml')
ap.add_argument('--robot', type=Path, default=Path.home() / 'waffle_mpx/simulation/waffle.usda')
ASSETS = Path(__file__).resolve().parent / 'assets'  # sim/assets 브랜치의 사진 기반 에셋
ap.add_argument('--props', type=Path, nargs='+', default=[ASSETS / 'matchaemon/carton.usda',
                                                          ASSETS / 'chocoemon/carton.usda',
                                                          ASSETS / 'pokemon_bottle/bottle.usda'])
ap.add_argument('--count', type=int, default=6)
ap.add_argument('--seed', type=int, default=None)
args = ap.parse_args()
args.props = [p for p in args.props if p.exists()] or exit('소품 USD가 없습니다: --props로 경로를 주세요')

from isaacsim import SimulationApp
app = SimulationApp({'headless': False, 'width': 1600, 'height': 900})
import carb
import carb.input
import omni.appwindow
import omni.usd
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics

USD = args.usd.resolve()  # 상대 경로면 안쪽 ./floor.jpg, ./bin.usdc 참조가 풀리지 않는다
COLLIDERS = '/persistent/physics/visualizationDisplayColliders'  # 0 끔, 2 전부

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.Scene.Define(stage, '/physicsScene')
stage.DefinePrim('/World/Arena').GetReferences().AddReference(str(USD))
from arena_random import sample_poses


def place(prim_path, pose):
    x = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(prim_path))
    x.SetTranslate(Gf.Vec3d(pose[0], pose[1], 0.0))
    x.SetRotate(Gf.Vec3f(0, 0, pose[2]))


UsdGeom.Xform.Define(stage, '/World/Robot').GetPrim().GetReferences().AddReference(str(args.robot))
for i in range(args.count):  # 소품 종류를 돌아가며 쓴다
    UsdGeom.Xform.Define(stage, f'/World/Prop_{i}').GetPrim().GetReferences().AddReference(
        str(args.props[i % len(args.props)]))
seed = [args.seed]


def shuffle():
    robot, props = sample_poses(args.layout, args.count, object_radius=0.035, seed=seed[0])
    seed[0] = None if seed[0] is None else seed[0] + 1
    place('/World/Robot', robot)
    for i, c in enumerate(props):
        place(f'/World/Prop_{i}', c)


shuffle()
UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(1000)
cam = UsdGeom.Camera.Define(stage, '/World/View')
cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100))  # 기본 1 m면 가까운 소품이 잘린다
xf = UsdGeom.XformCommonAPI(cam)
import yaml
_o = [q for w in yaml.safe_load(args.layout.read_text())['walls']['outer'] for q in w]
cx, cy = (min(q[0] for q in _o) + max(q[0] for q in _o)) / 2, (min(q[1] for q in _o) + max(q[1] for q in _o)) / 2
xf.SetTranslate(Gf.Vec3d(cx - 2.2, cy - 2.6, 1.8))  # 장면 가운데를 비스듬히 내려다본다
xf.SetRotate(Gf.Vec3f(60, 0, -40))
try:
    from omni.kit.viewport.utility import get_active_viewport
    get_active_viewport().camera_path = '/World/View'
except Exception as e:
    carb.log_warn(f'카메라 지정 실패: {e}')

settings = carb.settings.get_settings()
settings.set(COLLIDERS, 0)
settings.set('/rtx/raytracing/fractionalCutoutOpacity', True)  # 불투명도를 구멍(cutout)이 아니라 비침으로 그린다
mesh = UsdGeom.Imageable(stage.GetPrimAtPath('/World/Arena'))  # 숨기면 충돌 형상만 남는다


def on_key(e):
    if e.type != carb.input.KeyboardEventType.KEY_PRESS:
        return True
    if e.input == carb.input.KeyboardInput.F8:
        settings.set(COLLIDERS, 0 if settings.get(COLLIDERS) else 2)
    elif e.input == carb.input.KeyboardInput.F9:
        vis = mesh.ComputeVisibility()
        (mesh.MakeVisible if vis == UsdGeom.Tokens.invisible else mesh.MakeInvisible)()
    elif e.input == carb.input.KeyboardInput.F10:
        shuffle()
    return True


kb = omni.appwindow.get_default_app_window().get_keyboard()
sub = carb.input.acquire_input_interface().subscribe_to_keyboard_events(kb, on_key)
print('F8 충돌 형상, F9 장면 숨김, F10 다시 배치')
while app.is_running():
    app.update()
app.close()
