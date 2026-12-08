"""주행 구역 장면을 Isaac Sim 창으로 열고 로봇과 소품(말차에몽·초코에몽·포켓몬 병)을 무작위로 놓는다.
F8: 충돌 형상 표시 켜기/끄기, F9: 장면(보이는 면) 숨기기/보이기, F10: 다시 무작위 배치."""
import argparse
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument('--usd', type=Path, default=Path(__file__).resolve().parent / 'assets/arena_clean/arena_clean.usda')
ap.add_argument('--layout', type=Path, default=Path(__file__).resolve().parent / 'assets/arena_clean/layout.yaml')
ap.add_argument('--robot', type=Path, default=Path(__file__).resolve().parents[1] / 'simulation/arena_robot/waffle.usda')
MISSION_YAML = Path(__file__).resolve().parents[1] / 'logicat_mission/config/mission.yaml'
ap.add_argument('--arm-pose', type=float, nargs=4, metavar=('J1', 'J2', 'J3', 'J4'),
                help='팔 관절 [rad]. 기본은 mission.yaml planning_master arm.drive_pose(주행 자세), 0 0 0 0이면 변환 그대로')
ASSETS = Path(__file__).resolve().parent / 'assets'  # sim/assets 브랜치의 사진 기반 에셋
ap.add_argument('--props', type=Path, nargs='+', default=[ASSETS / 'matchaemon/carton.usda',
                                                          ASSETS / 'chocoemon/carton.usda',
                                                          ASSETS / 'pokemon_bottle/bottle.usda'])
ap.add_argument('--count', type=int, default=6)
ap.add_argument('--seed', type=int, default=None)
ap.add_argument('--wall-prop', action=argparse.BooleanOptionalAction, default=True,
                help='소품 하나를 벽 바로 앞에 두어 반사 확인')
ap.add_argument('--screenshot', type=Path, help='종료 전 장면 이미지를 저장')
ap.add_argument('--headless', action='store_true')
ap.add_argument('--steps', type=int, default=0, help='검증용 프레임 수, 0이면 계속 실행')
args = ap.parse_args()
for asset in [args.usd, args.layout, args.robot, *args.props]:
    if not asset.is_file():
        ap.error(f'파일이 없습니다: {asset}. 먼저 tools/run_arena.sh로 실행하세요.')
# 상대 경로로 참조하면 USD 안의 ./*.png·sublayer(콜라 캔 형상)가 풀리지 않아 질감이 까맣거나 안 보인다
args.robot = args.robot.resolve()
args.props = [p.resolve() for p in args.props]
if args.arm_pose is None:
    import yaml
    args.arm_pose = yaml.safe_load(MISSION_YAML.read_text())['planning_master']['ros__parameters']['arm']['drive_pose']

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless, 'width': 1600, 'height': 900})
import carb
import carb.input
import omni.appwindow
import omni.usd
import math
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

USD = args.usd.resolve()  # 상대 경로면 안쪽 ./floor.jpg, ./bin.usdc 참조가 풀리지 않는다
COLLIDERS = '/persistent/physics/visualizationDisplayColliders'  # 0 끔, 2 전부

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdPhysics.Scene.Define(stage, '/physicsScene')
stage.DefinePrim('/World/Arena').GetReferences().AddReference(str(USD))
from arena_random import sample_poses, wall_segments
import numpy as np


def place(prim_path, pose):
    x = UsdGeom.XformCommonAPI(stage.GetPrimAtPath(prim_path))
    x.SetTranslate(Gf.Vec3d(pose[0], pose[1], 0.0))
    x.SetRotate(Gf.Vec3f(0, 0, pose[2]))


UsdGeom.Xform.Define(stage, '/World/Robot').GetPrim().GetReferences().AddReference(str(args.robot))
# 물리 없이 보이기만: 변환된 USD의 링크는 URDF처럼 중첩돼 있고 관절 rpy가 0이라, 자식 링크를 관절 축으로 돌리면
# 그 자세가 된다(sim/view_mission.py와 같은 방식). 그리퍼는 변환 그대로(0).
ARM = {'link2': (0, (0, 0, 1)), 'link3': (1, (0, 1, 0)), 'link4': (2, (0, 1, 0)), 'link5': (3, (0, 1, 0))}
posed = []
for prim in Usd.PrimRange(stage.GetPrimAtPath('/World/Robot')):
    if prim.GetName() in ARM:
        i, axis = ARM[prim.GetName()]
        xf = UsdGeom.Xformable(prim)
        m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(*axis), math.degrees(args.arm_pose[i])))
        local = m * xf.GetLocalTransformation()
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(local)
        posed.append(prim.GetName())
    elif prim.GetName() in ('joint1', 'joint2', 'joint3', 'joint4') and prim.IsA(UsdPhysics.RevoluteJoint):
        # 관절 상태·목표도 같은 값으로(도 단위): 물리가 관절 0으로 링크를 되돌리지 않게
        deg = math.degrees(args.arm_pose[int(prim.GetName()[-1]) - 1])
        prim.CreateAttribute('state:angular:physics:position', Sdf.ValueTypeNames.Float).Set(deg)
        prim.CreateAttribute('drive:angular:physics:targetPosition', Sdf.ValueTypeNames.Float).Set(deg)
        posed.append(prim.GetName())
if len(posed) != 2 * len(ARM):
    carb.log_warn(f'팔 링크를 다 찾지 못함: {sorted(posed)}')
print(f"팔 자세 {list(args.arm_pose)} rad (링크·관절 {len(posed)}개)")
for i in range(args.count):  # 소품 종류를 돌아가며 쓴다
    UsdGeom.Xform.Define(stage, f'/World/Prop_{i}').GetPrim().GetReferences().AddReference(
        str(args.props[i % len(args.props)]))
seed = [args.seed]


def shuffle():
    fixed = None
    reserved = []
    if args.wall_prop and args.count:
        segs, layout = wall_segments(args.layout)
        outer = np.array([p for wall in layout['walls']['outer'] for p in wall])
        center = (outer.min(0) + outer.max(0)) / 2
        # 안쪽 칸막이 중앙을 사용하면 카메라에서 소품과 반사를 함께 보기 쉽다.
        a, b = segs[len(layout['walls']['outer'])] if layout['walls']['inner'] else segs[0]
        tangent = (b - a) / np.linalg.norm(b - a)
        normal = np.array([-tangent[1], tangent[0]])
        middle = (a + b) / 2
        if (center - middle) @ normal < 0:
            normal = -normal
        xy = middle + normal * (layout['panel']['thickness'] / 2 + 0.035 + 0.01)
        fixed = (float(xy[0]), float(xy[1]), float(np.degrees(np.arctan2(normal[1], normal[0]))))
        reserved = [(xy, 0.035)]
    robot, props = sample_poses(args.layout, args.count - int(fixed is not None),
                               object_radius=0.035, seed=seed[0], reserved=reserved)
    if fixed is not None:
        props.insert(0, fixed)
    seed[0] = None if seed[0] is None else seed[0] + 1
    place('/World/Robot', robot)
    for i, c in enumerate(props):
        place(f'/World/Prop_{i}', c)


shuffle()
UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(1000)
cam = UsdGeom.Camera.Define(stage, '/World/View')
cam.CreateFocalLengthAttr(24.0)  # 로봇과 울타리가 함께 보이는 넓은 화각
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


if not args.headless:
    kb = omni.appwindow.get_default_app_window().get_keyboard()
    sub = carb.input.acquire_input_interface().subscribe_to_keyboard_events(kb, on_key)
print('F8 충돌 형상, F9 장면 숨김, F10 다시 배치')
frame = 0
while app.is_running() and (not args.steps or frame < args.steps):
    app.update()
    frame += 1
if args.screenshot:
    import numpy as np
    import omni.replicator.core as rep
    from PIL import Image
    product = rep.create.render_product('/World/View', (1600, 900))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach(product)
    for _ in range(8):
        rep.orchestrator.step(rt_subframes=4)
    args.screenshot.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray(np.asarray(rgb.get_data())[..., :3]).save(args.screenshot)
print(f'장면 확인 완료: {frame} 프레임, 소품 {args.count}개')
app.close()
