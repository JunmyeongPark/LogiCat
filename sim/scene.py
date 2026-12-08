"""Build an Isaac Sim 6.1 robot USD and run the ROS camera, lidar and joint graphs.

Without --world the robot sits in a 4 x 4 m practice room. With --world (e.g. the Project 3 common map,
worlds/project3/usd/project3_layout.usda) that layout replaces the room; this merges project3_scene.py from
the Project 3 asset pack, which differed from this file only in the world and the start pose.
"""
import argparse
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

# Driving arm pose: joint1-4 [rad] + gripper_left_joint [m]. Same as arm_ready in the ros2_control xacro, the
# pose the real robot moves to at bringup (the OpenCR firmware stores none). Gripper at its lower limit.
ARM_READY = [0.0, -0.446, -1.072, 1.985, -0.010]  # observation pose since 2026-12-04 (was 0, -1.0, 0.7, 0.3)
# Real robot folded at rest (powered, torque on), read from OpenCR on 2026-12-01; gripper read -0.0137,
# clamped to the URDF limit. Pass with --arm-pose to start folded.
ARM_REST = [0.0353, -2.0862, 1.5171, 0.6865, -0.010]

parser = argparse.ArgumentParser()
parser.add_argument('urdf', type=Path)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--world', type=Path, help='Layout USD to load instead of the practice room')
parser.add_argument('--start', type=float, nargs=3, default=[0.0, 0.0, 0.0], metavar=('X', 'Y', 'YAW_DEG'),
                    help='Robot start pose in the world frame (Project 3 start zone: 0.55 0.55 0)')
parser.add_argument('--obstacle', choices=['none', 'bypass', 'blocking'], default='none',
                    help='Project 3 obstacle box variant (only with a --world that has /Obstacles)')
parser.add_argument('--arm-pose', type=float, nargs=5, default=ARM_READY, metavar=('J1', 'J2', 'J3', 'J4', 'GRIPPER'),
                    help='Arm and gripper start pose (default: the driving pose the real robot takes at bringup; '
                         'folded rest: %s)' % ' '.join(map(str, ARM_REST)))
parser.add_argument('--no-cameras', action='store_true', help='Skip the D435 rendering (LiDAR-only runs are faster)')
parser.add_argument('--stereo', action='store_true', help='Render the two D435 IR viewpoints for stereo cuVSLAM')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--steps', type=int, default=0, help='Stop after this many frames (0 runs continuously)')
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless})
import omni.replicator.core as rep
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.core.experimental.prims import Articulation
from ros_io import RosIO


def fixed_transform(frame, stop=None):
    joints = {j.find('child').get('link'): j for j in ET.parse(args.urdf).findall('joint')}
    matrix = Gf.Matrix4d(1)
    while frame in joints and frame != stop:
        joint = joints[frame]
        assert joint.get('type') == 'fixed'
        origin = joint.find('origin')
        if origin is None:
            origin = ET.Element('origin')
        xyz = [float(v) for v in origin.get('xyz','0 0 0').split()]
        r,p,y = [math.degrees(float(v)) for v in origin.get('rpy','0 0 0').split()]
        transform = Gf.Matrix4d(1)
        rotation = (Gf.Rotation(Gf.Vec3d.XAxis(), r) * Gf.Rotation(Gf.Vec3d.YAxis(), p)
                    * Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        transform.SetRotate(rotation)
        transform.SetTranslateOnly(Gf.Vec3d(*xyz))
        matrix *= transform
        frame = joint.find('parent').get('link')
    return matrix


def contact_material(stage, name, friction, combine):
    material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/'+name)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(friction)
    physics.CreateDynamicFrictionAttr(friction)
    physics.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def bind_contacts(stage, prims, base):
    # The real casters are ball casters, but the URDF models them as boxes that drag on the floor
    # and make the wheels slip while turning. Give tires grip and make the low base contacts frictionless.
    tire = contact_material(stage, 'tire', 1., 'max')
    caster = contact_material(stage, 'caster', 0., 'min')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    for prim in prims:
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = prim.GetParent()
        if parent.GetName().startswith('wheel_'):
            material = tire
        elif str(parent.GetPath()) == base and bounds.ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2] < .01:
            material = caster
        else:
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')


def camera_reader(stage, base, stream, stop=None):
    frame = 'pi_camera_optical_frame' if stream == 'pi' else f'camera_{stream}_optical_frame'
    cam = UsdGeom.Camera.Define(stage, base+'/sensor_'+stream)
    # USD camera looks down -Z with +Y up. ROS optical convention is +Z forward and +Y down.
    flip = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(),180))
    cam.AddTransformOp().Set(flip*fixed_transform(frame, stop))
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.0))
    cam.CreateHorizontalApertureAttr(20.0)
    cam.CreateVerticalApertureAttr(15.0)
    cam.CreateFocalLengthAttr(14.3 if stream in ('pi','color') else 10.5)
    product = rep.create.render_product(str(cam.GetPath()), (640,480))
    annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane' if stream=='depth' else 'rgb')
    annotator.attach(product)
    return product, annotator, float(cam.GetFocalLengthAttr().Get())*640/20


def build():
    args.output.mkdir(parents=True, exist_ok=True)
    # The importer writes converted/waffle_N when converted/waffle exists (40 MB each); waffle.usda below is a
    # self-contained export, so the previous conversion is not needed.
    shutil.rmtree(args.output.resolve()/'converted', ignore_errors=True)
    robot_usd = URDFImporter(URDFImporterConfig(
        urdf_path=str(args.urdf.resolve()), usd_path=str(args.output.resolve()/'converted'),
        merge_fixed_joints=True, fix_base=False, run_asset_transformer=False,
        joint_target_type={'wheel_.*':'velocity','joint[1-4]':'position','gripper_left_joint':'position'},
        override_joint_stiffness={'wheel_.*':0.,'joint[1-4]':20.,'gripper_left_joint':150.},
        override_joint_damping={'wheel_.*':1.,'joint[1-4]':1.,'gripper_left_joint':5.})).import_urdf()
    asset = args.output.resolve()/'waffle.usda'
    Sdf.Layer.FindOrOpen(robot_usd).Export(str(asset))
    print('Isaac Lab robot asset:',asset,flush=True)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage,'/World')
    stage.SetDefaultPrim(world.GetPrim())
    robot = stage.DefinePrim('/World/Robot','Xform')
    robot.GetReferences().AddReference(str(asset))
    pose = UsdGeom.Xformable(robot)
    pose.AddTranslateOp().Set(Gf.Vec3d(args.start[0], args.start[1], 0.0))
    pose.AddRotateZOp().Set(args.start[2])
    prims = list(Usd.PrimRange(robot))
    root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    base = next(p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName()=='base_footprint')
    base = str(base.GetPath())
    UsdPhysics.Scene.Define(stage,'/World/Physics')
    bind_contacts(stage, prims, base)
    UsdLux.DomeLight.Define(stage,'/World/Light').CreateIntensityAttr(800)
    if args.world:
        arena = stage.DefinePrim('/World/Project3','Xform')
        arena.GetReferences().AddReference(str(args.world.resolve()))
        obstacles = stage.GetPrimAtPath('/World/Project3/Obstacles')
        if obstacles:
            obstacles.GetVariantSets().GetVariantSet('obstacle').SetVariantSelection(args.obstacle)
        elif args.obstacle != 'none':
            raise SystemExit(f'--obstacle {args.obstacle}: {args.world} has no /Obstacles prim')
        # The Project 3 floor is a 2 cm slab. Back it with a thick invisible collider whose top is the floor
        # surface (z = 0) so a wheel pushed into the slab is never pushed out through its underside.
        ground = UsdGeom.Cube.Define(stage,'/World/GroundCollider')
        ground.CreateSizeAttr(1)
        ground.AddTranslateOp().Set(Gf.Vec3d(0,0,-0.5))
        ground.AddScaleOp().Set(Gf.Vec3f(50,50,1))
        UsdPhysics.CollisionAPI.Apply(ground.GetPrim())
        ground.MakeInvisible()
    else:
        boxes = [('Floor',(0,0,-.05),(6,6,.1)),('Back',(-2,0,.22),(.1,4,.44)),
                 ('Front',(2,0,.22),(.1,4,.44)),('Left',(0,2,.22),(4,.1,.44)),
                 ('Right',(0,-2,.22),(4,.1,.44)),('Block',(1,.4,.18),(.4,.3,.36))]
        for name, xyz, size in boxes:
            box = UsdGeom.Cube.Define(stage,'/World/'+name)
            box.CreateSizeAttr(1)
            box.AddTranslateOp().Set(Gf.Vec3d(*xyz))
            box.AddScaleOp().Set(Gf.Vec3f(*size))
            UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    cameras = {}
    if not args.no_cameras:
        streams = ['color','depth','infra1','infra2'] if args.stereo else ['color','depth']
        # The D435 rides on link5 (wrist) when its frames hang off link5 through fixed joints (wrist_d435, and the
        # older project3_cameras URDF, which also had a Pi camera on the base); otherwise it is the front D435.
        urdf_joints = {j.find('child').get('link'): j for j in ET.parse(args.urdf).findall('joint')}
        frame = 'camera_color_optical_frame'
        while frame in urdf_joints and urdf_joints[frame].get('type') == 'fixed':
            frame = urdf_joints[frame].find('parent').get('link')
        on_wrist = frame == 'link5'
        dual = 'pi_camera_optical_frame' in urdf_joints
        wrist = next((p for p in prims if p.GetName() == 'link5' and p.HasAPI(UsdPhysics.RigidBodyAPI)), None)
        if on_wrist and wrist is None:
            raise RuntimeError('Cannot attach the D435: link5 rigid body is missing')
        cameras = {s: camera_reader(stage, str(wrist.GetPath()) if on_wrist else base, s,
                                    'link5' if on_wrist else None) for s in streams}
        if dual:
            cameras['pi'] = camera_reader(stage, base, 'pi')
        color_product,_,f = cameras['color']
        aligned = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
        aligned.attach(color_product)
        cameras['aligned_depth_to_color'] = (color_product,aligned,f)
    stage.GetRootLayer().Export(str(args.output.resolve()/'scene.usda'))
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    body = Articulation(str(root.GetPath()))
    # Start the arm in the real robot's pose; the controllers then hold whatever /isaac/joint_states reports.
    names = ['joint1','joint2','joint3','joint4','gripper_left_joint']
    values = list(args.arm_pose)
    if 'gripper_right_joint' in body.dof_names:  # mimic of the left finger
        names.append('gripper_right_joint')
        values.append(args.arm_pose[4])
    ids = body.get_dof_indices(names)
    body.set_dof_positions(values, dof_indices=ids)
    body.set_dof_velocities([0.]*len(values), dof_indices=ids)
    body.set_dof_position_targets(values, dof_indices=ids)
    for _ in range(5):
        app.update()
    bridge = RosIO(body, cameras, fixed_transform('base_scan'))
    count = 0
    try:
        while app.is_running() and (args.steps == 0 or count < args.steps):
            app.update()
            bridge.step(timeline.get_current_time(),count)
            count += 1
    finally:
        bridge.close()


try:
    build()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
