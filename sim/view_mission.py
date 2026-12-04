"""Watch logicat_mission/test/mission_flow_world.py in Isaac Sim (viewer only: no physics, no sensors).

The fake world runs the real mission_node; this window follows it over ROS:
  /tf (map -> odom = robot pose), /joint_states (arm and gripper), /world/objects (objects, bins, boxes, walls,
  the mission state line, the arena offset).
The robot USD's links are nested like the URDF, so each joint is shown by rotating its child link about the joint
axis (no articulation, nothing simulated). In the arena scenario the scanned arena USD is shown; otherwise walls are
drawn as plain blocks.

    source /opt/ros/lyrical/setup.bash
    ROS_DOMAIN_ID=88 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONPATH="$PYTHONPATH:/usr/lib/python3/dist-packages" \
      ~/pa-course/.venv-isaacsim/bin/python sim/view_mission.py
    # other terminal (same ROS_DOMAIN_ID): python3 logicat_mission/test/mission_flow_world.py --scenario arena
"""
import argparse
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
ap = argparse.ArgumentParser()
ap.add_argument('--urdf', type=Path, default=None,
                help='current robot: URDF from tools/export_urdf.py, converted at start (preferred)')
ap.add_argument('--robot', type=Path, default=Path.home() / 'waffle_mpx/simulation/waffle.usda',
                help='robot USD when no --urdf is given (old export)')
ap.add_argument('--arena', type=Path, default=HERE / 'assets/arena_clean/arena_clean.usda')
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': False, 'width': 1600, 'height': 900})
import carb  # noqa: E402
import omni.ui as ui  # noqa: E402
import omni.usd  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade  # noqa: E402
import rclpy  # noqa: E402
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from sensor_msgs.msg import JointState  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402

ASSETS = HERE / 'assets'
PROPS = {'can': ASSETS / 'coke/coke_0.usda', 'bottle': ASSETS / 'pokemon_bottle/bottle.usda',
         'carton': ASSETS / 'chocoemon/carton.usda'}
JOINTS = {  # child link prim name: (joint, kind, axis)
    'link2': ('joint1', 'rot', (0, 0, 1)), 'link3': ('joint2', 'rot', (0, 1, 0)), 'link4': ('joint3', 'rot', (0, 1, 0)),
    'link5': ('joint4', 'rot', (0, 1, 0)), 'gripper_left_link': ('gripper_left_joint', 'slide', (0, 1, 0)),
    'gripper_right_link': ('gripper_left_joint', 'slide', (0, -1, 0))}

ctx = omni.usd.get_context()
ctx.new_stage()
stage = ctx.get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdLux.DomeLight.Define(stage, '/World/Dome').CreateIntensityAttr(1000)
UsdLux.DistantLight.Define(stage, '/World/Sun').CreateIntensityAttr(1500)


def material(name, rgb):
    m = UsdShade.Material.Define(stage, f'/World/Looks/{name}')
    sh = UsdShade.Shader.Define(stage, f'/World/Looks/{name}/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.6)
    m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return m


LOOKS = {'wall': material('wall', (0.75, 0.75, 0.78)), 'box': material('box', (0.62, 0.45, 0.28)),
         'bin': material('bin', (0.95, 0.95, 0.95)), 'tag': material('tag', (0.05, 0.05, 0.05)),
         'floor': material('floor', (0.35, 0.35, 0.37)), 'dyn': material('dyn', (0.85, 0.2, 0.2))}


TAG_LOOKS = {}


def tag_look(tag):
    """UsdPreviewSurface with the tag36h11 image (sim/assets/apriltag) as its colour."""
    if tag not in TAG_LOOKS:
        png = ASSETS / f'apriltag/tag36h11_{int(tag):05d}.png'
        if not png.exists():
            return LOOKS['tag']
        base = f'/World/Looks/tag_{int(tag)}'
        m = UsdShade.Material.Define(stage, base)
        st = UsdShade.Shader.Define(stage, f'{base}/st')
        st.CreateIdAttr('UsdPrimvarReader_float2')
        st.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(stage, f'{base}/image')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(png))
        tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
        tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), 'result')
        sh = UsdShade.Shader.Define(stage, f'{base}/Shader')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
        sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(0.8)
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
        TAG_LOOKS[tag] = m
    return TAG_LOOKS[tag]


def tag_quad(path, x, y, yaw_deg, tag, size=0.08, z=0.083):
    """The bin's AprilTag: a size x size square (white border included), centre z above the floor, at (x, y) on the
    bin front, facing away from the bin (-(cos yaw, sin yaw)), image upright and not mirrored for the robot."""
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    rx, ry, h = s_ * size / 2, -c * size / 2, size / 2      # image right as seen by the robot, half size
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([Gf.Vec3f(x - rx, y - ry, z - h), Gf.Vec3f(x + rx, y + ry, z - h),
                           Gf.Vec3f(x + rx, y + ry, z + h), Gf.Vec3f(x - rx, y - ry, z + h)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([Gf.Vec3f(-c, -s_, 0.0)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateDoubleSidedAttr(True)
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
        [Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1), Gf.Vec2f(0, 1)])
    UsdShade.MaterialBindingAPI(mesh.GetPrim()).Bind(tag_look(tag))
    return mesh


def block(path, x0, y0, x1, y1, height, look, z0=0.0):
    c = UsdGeom.Cube.Define(stage, path)
    c.CreateSizeAttr(1.0)
    xf = UsdGeom.XformCommonAPI(c)
    xf.SetTranslate(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, z0 + height / 2))
    xf.SetScale(Gf.Vec3f(max(x1 - x0, 1e-3), max(y1 - y0, 1e-3), height))
    UsdShade.MaterialBindingAPI(c.GetPrim()).Bind(LOOKS[look])
    return c


def place(prim, x, y, yaw_deg=0.0, z=0.0, tilt=(0.0, 0.0)):
    xf = UsdGeom.XformCommonAPI(prim)
    xf.SetTranslate(Gf.Vec3d(x, y, z))
    xf.SetRotate(Gf.Vec3f(tilt[0], tilt[1], yaw_deg))   # X, then Y, then Z (yaw) about the fixed axes


# Lying object (FloorObject.POSTURE_LYING = 2) in the prop USDs (origin at the bottom centre, long axis z, length L):
# the tilt that lays it down, the height of its centre line above the floor, and L (to put the middle, not the
# end, at the object's x, y). The carton lies on its broad face; its long axis is along -y after the tilt.
LIE = {'can': ((0.0, 90.0), 0.027, 0.133), 'bottle': ((0.0, 90.0), 0.0265, 0.170),
       'carton': ((90.0, 0.0), 0.018, 0.115)}


def lay(prim, cls, x, y, yaw_deg):
    tilt, z, length = LIE[cls]
    yaw = yaw_deg - (90.0 if tilt[0] else 0.0)   # long axis along yaw_deg
    mid = Gf.Vec3d(0.0, 0.0, length / 2)         # middle of the long axis, rotated like the prop (X, Y, then Z)
    for axis, deg in ((Gf.Vec3d.XAxis(), tilt[0]), (Gf.Vec3d.YAxis(), tilt[1]), (Gf.Vec3d.ZAxis(), yaw)):
        mid = Gf.Rotation(axis, deg).TransformDir(mid)
    place(prim, x - mid[0], y - mid[1], yaw, z, tilt)


robot_usd = args.robot
if args.urdf:   # same importer settings as sim/scene.py
    import shutil
    import tempfile
    from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
    out = Path(tempfile.mkdtemp(prefix='view_mission_robot_'))
    shutil.rmtree(out / 'converted', ignore_errors=True)
    converted = URDFImporter(URDFImporterConfig(
        urdf_path=str(args.urdf.resolve()), usd_path=str(out / 'converted'), merge_fixed_joints=True, fix_base=False,
        run_asset_transformer=False)).import_urdf()
    robot_usd = out / 'waffle.usda'
    Sdf.Layer.FindOrOpen(converted).Export(str(robot_usd))
    carb.log_warn(f'view_mission: robot from {args.urdf} -> {robot_usd}')
robot = UsdGeom.Xform.Define(stage, '/World/Robot')
robot.GetPrim().GetReferences().AddReference(str(robot_usd))
links = {}
for prim in stage.Traverse():
    if prim.GetName() in JOINTS and str(prim.GetPath()).startswith('/World/Robot'):
        xf = UsdGeom.Xformable(prim)
        links[prim.GetName()] = (xf, xf.GetLocalTransformation())
carb.log_warn(f'view_mission: robot links {sorted(links)}')

state = dict(world=None, pose=None, joints={}, built=None)
dyn_shown = [False]
props, extras = {}, []


def build(world):
    """(Re)build the scene for a scenario: arena USD or walls, bins, boxes, objects."""
    for p in extras:
        stage.RemovePrim(p)
    extras.clear()
    for p in list(props.values()):
        stage.RemovePrim(p)
    props.clear()
    ox, oy = world['offset']
    if world['arena']:
        stage.DefinePrim('/World/Arena').GetReferences().AddReference(world.get('arena_usd') or str(args.arena))
        extras.append('/World/Arena')
    else:
        w, h = world.get('size', [2.0, 2.3])
        block('/World/Floor', -0.2, -0.2, w + 0.2, h + 0.2, 0.01, 'floor', z0=-0.01)
        extras.append('/World/Floor')
        for i, (x0, y0, x1, y1) in enumerate(world['walls']):
            block(f'/World/Wall_{i}', x0 - ox, y0 - oy, x1 - ox, y1 - oy, 0.40, 'wall')
            extras.append(f'/World/Wall_{i}')
    for i, (x0, y0, x1, y1) in enumerate(world['boxes']):
        block(f'/World/Box_{i}', x0 - ox, y0 - oy, x1 - ox, y1 - oy, world.get('box_h', 0.205), 'box')
        extras.append(f'/World/Box_{i}')
    for i, b in enumerate(world['bins']):   # bins (unless the arena USD has them) and the tag on the robot side
        x, y = b['x'] - ox, b['y'] - oy
        sx, sy = world.get('bin_size', [0.2, 0.2])
        along_x = abs(math.cos(math.radians(b.get('yaw', 90.0)))) > 0.5
        hx, hy = (sx / 2, sy / 2) if along_x else (sy / 2, sx / 2)
        if world.get('draw_bins', True):
            block(f'/World/Bin_{i}', x - hx, y - hy, x + hx, y + hy, 0.16, 'bin')
            extras.append(f'/World/Bin_{i}')
        tx, ty = b.get('tag_xy', [b['x'], b['y'] - hy])   # map coordinates
        tag_quad(f'/World/Bin_{i}_tag', tx - ox, ty - oy, b.get('yaw', 90.0), b.get('tag', 0))   # tag36h11 image
        extras.append(f'/World/Bin_{i}_tag')
    for i, o in enumerate(world['objects']):
        path = f'/World/Object_{i}'
        UsdGeom.Xform.Define(stage, path).GetPrim().GetReferences().AddReference(str(PROPS[o['cls']]))
        props[i] = path
    w, h = world.get('size', [2.0, 2.3])   # look at the middle of the map from the south-west, above
    cxf.SetTranslate(Gf.Vec3d(w / 2 - ox - 1.2, h / 2 - oy - 2.1, 2.3))
    cxf.SetRotate(Gf.Vec3f(52, 0, -28))
    state['built'] = world['scenario']
    dyn_shown[0] = False


def on_world(msg):
    state['world'] = json.loads(msg.data)


def on_tf(msg):
    for t in msg.transforms:
        if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
            q = t.transform.rotation
            state['pose'] = (t.transform.translation.x, t.transform.translation.y,
                             math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


def on_joints(msg):
    state['joints'].update(dict(zip(msg.name, msg.position)))


rclpy.init()
node = rclpy.create_node('mission_viewer')
node.create_subscription(String, '/world/objects', on_world, 5)
node.create_subscription(TFMessage, '/tf', on_tf, 50)
node.create_subscription(JointState, '/joint_states', on_joints, 10)

cam = UsdGeom.Camera.Define(stage, '/World/View')
cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 100))
cxf = UsdGeom.XformCommonAPI(cam)
cxf.SetTranslate(Gf.Vec3d(-2.0, -2.9, 2.2))
cxf.SetRotate(Gf.Vec3f(55, 0, -35))
try:
    from omni.kit.viewport.utility import get_active_viewport
    get_active_viewport().camera_path = '/World/View'
except Exception as e:  # noqa: BLE001
    carb.log_warn(f'camera: {e}')
carb.settings.get_settings().set('/rtx/raytracing/fractionalCutoutOpacity', True)

window = ui.Window('Mission', width=760, height=90)
with window.frame:
    with ui.VStack():
        label = ui.Label('waiting for /world/objects (start mission_flow_world.py)', word_wrap=True)
        label2 = ui.Label('')

print('view_mission: waiting for the fake world on ROS_DOMAIN_ID', flush=True)
while app.is_running():
    rclpy.spin_once(node, timeout_sec=0.0)
    w = state['world']
    for name, (xf, base) in links.items():
        joint, kind, axis = JOINTS[name]
        q = state['joints'].get(joint)
        if q is None:
            continue
        if kind == 'rot':
            m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(*axis), math.degrees(q)))
        else:
            m = Gf.Matrix4d().SetTranslate(Gf.Vec3d(*[a * q for a in axis]))
        ops = xf.GetOrderedXformOps()
        if len(ops) == 1 and ops[0].GetOpType() == UsdGeom.XformOp.TypeTransform:
            ops[0].Set(m * base)
        else:
            xf.ClearXformOpOrder()
            xf.AddTransformOp().Set(m * base)
    if w:
        if state['built'] != w['scenario']:
            build(w)
        ox, oy = w['offset']
        if state['pose']:   # robot first: a held object follows its gripper
            x, y, yaw = state['pose']
            place(robot.GetPrim(), x - ox, y - oy, math.degrees(yaw))
        for i, o in enumerate(w['objects']):
            p = stage.GetPrimAtPath(props.get(i, ''))
            if not p:
                continue
            UsdGeom.Imageable(p).MakeVisible()
            if o['state'] == 'held' and state['pose'] and 'link5' in links:
                # between the fingers: the grasp point (link5 frame 0.135, 0, -0.0016) at 0.7 of the object height
                m5 = links['link5'][0].ComputeLocalToWorldTransform(Usd.TimeCode.Default())
                g = m5.Transform(Gf.Vec3d(0.135, 0.0, -0.0016))
                place(p, g[0], g[1], math.degrees(state['pose'][2]), g[2] - 0.7 * o.get('h', 0.12))
            elif o['state'] == 'floor' and o.get('posture') == 2 and o['cls'] in LIE:   # lying on the floor
                lay(p, o['cls'], o['x'] - ox, o['y'] - oy, o.get('yaw', 0.0))
            else:   # standing on the floor, or in its bin ('placed' carries the bin centre)
                place(p, o['x'] - ox, o['y'] - oy, o.get('yaw', 0.0) if o['state'] == 'floor' else 0.0,
                      0.01 if o['state'] == 'placed' else 0.0)
        if w['dynamic'] and not dyn_shown[0]:
            x0, y0, x1, y1 = w['dynamic']
            block('/World/Dynamic', x0 - ox, y0 - oy, x1 - ox, y1 - oy, 0.205, 'dyn')
            extras.append('/World/Dynamic')
            dyn_shown[0] = True
        held = sum(o['state'] == 'held' for o in w['objects'])
        placed = sum(o['state'] == 'placed' for o in w['objects'])
        label.text = f"[{w['scenario']}] {w['mission']}"
        label2.text = f'placed {placed}/3, holding {held}' + ('  |  red block: box that appeared while driving'
                                                             if w['dynamic'] else '')
    app.update()
node.destroy_node()
rclpy.shutdown()
app.close()
