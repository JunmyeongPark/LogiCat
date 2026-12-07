"""Isaac Sim teacher demonstrations for SmolVLA: wrist D435 view, pick a red cola can off the floor.

Scene: the project-3 wrist URDF (LogiCat description) on a flat floor, one slim can (53 x 134 mm, the project-3
`can_slim` size) standing on the floor in front of the robot. Every episode starts from the pick-view pose (see PICK_VIEW_POSE) with
the gripper closed (the real setting), and an IK teacher opens the gripper, approaches, closes and lifts the can.
Each control step stores the wrist RGB frame (what the policy sees), the joint state and the commanded joint targets.

Domain randomization instead of measurement (project rule): floor colour/roughness, dome and sun light, can position,
can spin (label side), can mass, start pose noise, grasp height and tool pitch.

Wrist camera: URDF mount (link5 -> colour optical frame) with the real colour intrinsics (fx = fy = 607 px at
640 x 480). The real observation-pose joint values do not reproduce the real view through the URDF (FK tilt ~41 deg
shallower than the measured floor plane, docs/wrist-camera-experiment-2026-12-02.md), so the sim start pose is the
URDF pose whose view is closest to the measured one (see OBS_POSE).

    ~/IsaacLab/.venv/bin/python sim/can_teacher.py ~/waffle_mpx/simulation/wristcan/waffle_wrist.urdf OUT --episodes 200
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('urdf', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--episodes', type=int, default=10, help='attempts (failed ones are kept but marked)')
parser.add_argument('--seed', type=int, default=0)
parser.add_argument('--fps', type=float, default=10.)
parser.add_argument('--robot-dir', type=Path, help='cache for the imported robot USD (default: next to the URDF)')
parser.add_argument('--depth-every', type=int, default=0, help='also save aligned depth every N steps (0: first frame only)')
parser.add_argument('--show', action='store_true')
parser.add_argument('--near-clip', type=float, default=.04, help='m; hides the D435 body/bracket the lens sits in')
parser.add_argument('--object', help='sim/assets object instead of the drawn can: ' + ', '.join(
    ['coke', 'pokemon_bottle', 'chocoemon', 'matchaemon']))
parser.add_argument('--gray-floor', action='store_true', help='plain mid-grey floor (no colour randomization)')
parser.add_argument('--overview', action='store_true', help='also save a third-person view per step (for people)')
args = parser.parse_args()
args.output = args.output.resolve()
(args.output / 'episodes').mkdir(parents=True, exist_ok=True)

from isaacsim import SimulationApp
app = SimulationApp({'headless': not args.show, 'width': 640, 'height': 480})
import carb
carb.settings.get_settings().set('/rtx/raytracing/fractionalCutoutOpacity', True)  # 반투명 칸막이를 반사가 아니라 비침으로 그린다
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from PIL import Image, ImageDraw, ImageFont
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

sys.path.insert(0, str(Path(__file__).resolve().parent))
from can_teacher_ik import (CAN_H, CAN_R, CX, CY, FX, GRIP_CLOSED, H, J1_X, JOINTS, L5_CAM, OBJECTS,  # noqa: E402
                            PICK_VIEW_POSE, Teacher, W, grip_cmd_to_sim, grip_sim_to_cmd, top_grasp_height)

ASSETS = Path(__file__).resolve().parent / 'assets'


def label_texture(path, rng):
    """An original red cola-can label (not a copy of any brand artwork): red body, white wave band, white lettering,
    silver rims. u wraps around the can, v runs bottom -> top."""
    w, h = 1024, 512
    red = tuple(int(c) for c in rng.uniform([185, 0, 10], [235, 25, 35]))
    img = Image.new('RGB', (w, h), red)
    d = ImageDraw.Draw(img)
    ys = np.arange(w)
    phase = rng.uniform(0, 2 * np.pi)
    wave = h * (.36 + .07 * np.sin(2 * np.pi * ys / w * 2 + phase))
    for x, y in zip(ys, wave):
        d.line([(x, y - 10), (x, y + 10)], fill=(248, 248, 248))
    try:
        font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans-BoldOblique.ttf', 120)
    except OSError:
        font = ImageFont.load_default()
    for cx in (w * .25, w * .75):
        d.text((cx, h * .62), 'COLA', fill=(250, 250, 250), font=font, anchor='mm')
    d.rectangle([0, 0, w, 22], fill=(190, 192, 196))
    d.rectangle([0, h - 22, w, h], fill=(190, 192, 196))
    img.save(path)


def preview_material(stage, path, rgb=None, texture=None, roughness=.5, metallic=0.):
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + '/Surface')
    shader.CreateIdAttr('UsdPreviewSurface')
    shader.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    shader.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    if texture:
        reader = UsdShade.Shader.Define(stage, path + '/St')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(stage, path + '/Tex')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(texture))
        tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    else:
        shader.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), 'surface')
    return mat, shader


def build_can(stage, label_png):
    root = UsdGeom.Xform.Define(stage, '/World/Can')
    root.AddTranslateOp().Set(Gf.Vec3d(1.5, 0, 0))  # parked away from the robot until the first reset
    prim = root.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(prim)
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(.012)
    # collision: plain cylinder, not rendered
    col = UsdGeom.Cylinder.Define(stage, '/World/Can/Collision')
    col.CreateRadiusAttr(CAN_R)
    col.CreateHeightAttr(CAN_H)
    col.CreateAxisAttr('Z')
    col.AddTranslateOp().Set(Gf.Vec3d(0, 0, CAN_H / 2))
    col.CreatePurposeAttr('guide')
    UsdPhysics.CollisionAPI.Apply(col.GetPrim())
    phys = UsdShade.Material.Define(stage, '/World/Looks/CanPhysics')
    api = UsdPhysics.MaterialAPI.Apply(phys.GetPrim())
    api.CreateStaticFrictionAttr(.7)
    api.CreateDynamicFrictionAttr(.6)
    UsdShade.MaterialBindingAPI.Apply(col.GetPrim()).Bind(phys, materialPurpose='physics')
    # visual: UV-mapped side + silver caps
    n = 64
    pts, st, idx, cnt = [], [], [], []
    for i in range(n + 1):
        a = 2 * math.pi * i / n
        for v in (0., 1.):
            pts.append(Gf.Vec3f(CAN_R * math.cos(a), CAN_R * math.sin(a), v * CAN_H))
            st.append(Gf.Vec2f(i / n, v))
    for i in range(n):
        b = 2 * i
        idx += [b, b + 2, b + 3, b + 1]
        cnt.append(4)
    side = UsdGeom.Mesh.Define(stage, '/World/Can/Label')
    side.CreatePointsAttr(Vt.Vec3fArray(pts))
    side.CreateFaceVertexIndicesAttr(idx)
    side.CreateFaceVertexCountsAttr(cnt)
    side.CreateSubdivisionSchemeAttr('none')
    UsdGeom.PrimvarsAPI(side).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                            UsdGeom.Tokens.vertex).Set(Vt.Vec2fArray(st))
    label_mat, _ = preview_material(stage, '/World/Looks/CanLabel', texture=label_png, roughness=.35, metallic=.3)
    UsdShade.MaterialBindingAPI.Apply(side.GetPrim()).Bind(label_mat)
    silver, _ = preview_material(stage, '/World/Looks/CanLid', rgb=(.62, .63, .66), roughness=.45, metallic=.5)
    for name, z in (('Top', CAN_H - .002), ('Bottom', .001)):
        cap = UsdGeom.Cylinder.Define(stage, f'/World/Can/{name}')
        cap.CreateRadiusAttr(CAN_R - .002)
        cap.CreateHeightAttr(.003)
        cap.AddTranslateOp().Set(Gf.Vec3d(0, 0, z))
        UsdShade.MaterialBindingAPI.Apply(cap.GetPrim()).Bind(silver)
    return str(root.GetPath()), mass


def load_asset(stage, usd, mass_kg, friction_mat):
    """Reference a sim/assets object (rigid body at its default prim, origin at the bottom centre) as /World/Can."""
    prim = stage.DefinePrim('/World/Can', 'Xform')
    prim.GetReferences().AddReference(str(ASSETS / usd))
    UsdGeom.Xformable(prim).AddTranslateOp().Set(Gf.Vec3d(1.5, 0, 0))  # parked until the first reset
    mass = UsdPhysics.MassAPI.Apply(prim)
    mass.CreateMassAttr(mass_kg)
    for p in Usd.PrimRange(prim):
        if p.HasAPI(UsdPhysics.CollisionAPI):
            UsdShade.MaterialBindingAPI.Apply(p).Bind(friction_mat, materialPurpose='physics')
    box = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render', 'guide']).ComputeLocalBound(prim)
    height = float(box.ComputeAlignedRange().GetMax()[2])
    return str(prim.GetPath()), mass, height


def import_robot():
    out = (args.robot_dir or args.urdf.parent / 'robot_usd').resolve()
    asset = out / 'waffle.usda'
    if not asset.exists():
        robot_usd = URDFImporter(URDFImporterConfig(
            urdf_path=str(args.urdf.resolve()), usd_path=str(out / 'converted'),
            merge_fixed_joints=True, fix_base=False, run_asset_transformer=False,
            joint_target_type={'wheel_.*': 'velocity', 'joint[1-4]': 'position', 'gripper_left_joint': 'position'},
            override_joint_stiffness={'wheel_.*': 0., 'joint[1-4]': 20., 'gripper_left_joint': 150.},
            override_joint_damping={'wheel_.*': 1., 'joint[1-4]': 1., 'gripper_left_joint': 5.})).import_urdf()
        out.mkdir(parents=True, exist_ok=True)
        Sdf.Layer.FindOrOpen(robot_usd).Export(str(asset))
    return asset


def gf_matrix(m):
    return Gf.Matrix4d(*np.asarray(m, float).T.flatten().tolist())


def quat_wxyz_to_matrix(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def main():
    rng = np.random.default_rng(args.seed)
    assets = args.output / 'assets'
    assets.mkdir(exist_ok=True)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage, '/World')
    stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/Physics')
    PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()).CreateTimeStepsPerSecondAttr(240)
    robot = stage.DefinePrim('/World/Robot', 'Xform')
    robot.GetReferences().AddReference(str(import_robot()))
    prims = list(Usd.PrimRange(robot))
    root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    link5 = next(p for p in prims if p.GetName() == 'link5' and p.HasAPI(UsdPhysics.RigidBodyAPI))
    # The wrist bracket / D435 collision meshes overlap link5 and the fingers: self-collision would kick the robot.
    PhysxSchema.PhysxArticulationAPI.Apply(root).CreateEnabledSelfCollisionsAttr(False)
    for p in prims:  # 1 cm red debug box of end_effector_link: not on the real arm
        if p.IsA(UsdGeom.Cube) and (p.GetName() == 'end_effector_link' or str(p.GetPath()).endswith('/link5/box')):
            UsdGeom.Imageable(p).MakeInvisible()
    # floor
    floor = UsdGeom.Cube.Define(stage, '/World/Floor')
    floor.CreateSizeAttr(1.)
    floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -.05))
    floor.AddScaleOp().Set(Gf.Vec3f(4, 4, .1))
    UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
    floor_mat, floor_shader = preview_material(stage, '/World/Looks/Floor', rgb=(.5, .5, .5), roughness=.7)
    UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(floor_mat)
    fphys = UsdShade.Material.Define(stage, '/World/Looks/FloorPhysics')
    fapi = UsdPhysics.MaterialAPI.Apply(fphys.GetPrim())
    fapi.CreateStaticFrictionAttr(.8)
    fapi.CreateDynamicFrictionAttr(.7)
    UsdShade.MaterialBindingAPI.Apply(floor.GetPrim()).Bind(fphys, materialPurpose='physics')
    dome = UsdLux.DomeLight.Define(stage, '/World/Dome')
    sun = UsdLux.DistantLight.Define(stage, '/World/Sun')
    sun_rot = sun.AddRotateXYZOp()
    # high-friction fingers (the can is 53 mm across, close to the 2 x 19 mm stroke)
    rubber = UsdShade.Material.Define(stage, '/World/Looks/FingerRubber')
    rapi = UsdPhysics.MaterialAPI.Apply(rubber.GetPrim())
    rapi.CreateStaticFrictionAttr(1.2)
    rapi.CreateDynamicFrictionAttr(1.0)
    for side in ('left', 'right'):
        link = next(p for p in prims if p.GetName() == f'gripper_{side}_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
        for p in Usd.PrimRange(link):
            if p.HasAPI(UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(rubber, materialPurpose='physics')
    for joint in prims:  # same drives as sim/evaluate_pick_place.py
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in JOINTS[:4]:
            drive = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            drive.CreateStiffnessAttr(1.75)
            drive.CreateDampingAttr(.085)
        if joint.GetName() in ('gripper_left_joint', 'gripper_right_joint') and joint.IsA(UsdPhysics.PrismaticJoint):
            drive = UsdPhysics.DriveAPI.Apply(joint, 'linear')
            drive.CreateStiffnessAttr(1200.)
            drive.CreateDampingAttr(12.)
    # wrist camera with the real intrinsics, USD camera looks down -Z with +Y up
    cam = UsdGeom.Camera.Define(stage, str(link5.GetPath()) + '/wrist_color')
    cam.AddTransformOp().Set(gf_matrix(L5_CAM @ np.diag([1., -1., -1., 1.])))
    cam.CreateClippingRangeAttr(Gf.Vec2f(args.near_clip, 100.))
    cam.CreateHorizontalApertureAttr(20.)
    cam.CreateVerticalApertureAttr(15.)
    cam.CreateFocalLengthAttr(FX * 20. / W)
    product = rep.create.render_product(str(cam.GetPath()), (W, H))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach(product)
    depth = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    depth.attach(product)
    obj = OBJECTS[args.object] if args.object else None
    if obj:  # one variant per run (coke has six); varying it per episode would mean re-referencing the prim
        usd = obj['usd'][int(rng.integers(len(obj['usd'])))]
        grip_mat = UsdShade.Material.Define(stage, '/World/Looks/ObjectPhysics')
        gapi = UsdPhysics.MaterialAPI.Apply(grip_mat.GetPrim())
        gapi.CreateStaticFrictionAttr(.7)
        gapi.CreateDynamicFrictionAttr(.6)
        can_path, can_mass, obj_height = load_asset(stage, usd, obj['mass'], grip_mat)
        body_top = obj['body_top'] or obj_height
        task = f"pick up the {obj['cls']}"
        label_png = None
    else:
        label_png = assets / 'can_label_000.png'
        label_texture(label_png, rng)
        can_path, can_mass = build_can(stage, label_png)
        label_file = UsdShade.Shader(stage.GetPrimAtPath('/World/Looks/CanLabel/Tex')).GetInput('file')
        usd, task = None, 'pick up the can'
    if args.overview:  # behind-left of the robot, looking at the pick area
        over = UsdGeom.Camera.Define(stage, '/World/Overview')
        eye, at = np.array([-.30, .60, .55]), np.array([.15, 0., .06])
        back = (eye - at) / np.linalg.norm(eye - at)  # USD camera looks down -Z with +Y up
        right = np.cross([0., 0., 1.], back)
        right /= np.linalg.norm(right)
        cam_to_world = np.eye(4)
        cam_to_world[:3, :3] = np.column_stack([right, np.cross(back, right), back])
        cam_to_world[:3, 3] = eye
        over.AddTransformOp().Set(gf_matrix(cam_to_world))
        over.CreateFocalLengthAttr(22.)
        over.CreateClippingRangeAttr(Gf.Vec2f(.05, 100.))  # USD default near clip is 1 m: the robot would vanish
        over_rgb = rep.AnnotatorRegistry.get_annotator('rgb')
        over_rgb.attach(rep.create.render_product(str(over.GetPath()), (W, H)))

    clock = omni.timeline.get_timeline_interface()
    clock.set_target_framerate(60)
    clock.play()

    def advance(seconds):
        end = clock.get_current_time() + seconds
        for _ in range(math.ceil(seconds * 240) + 120):
            app.update()
            if clock.get_current_time() >= end - 1e-6:
                return
        raise RuntimeError('Physics clock did not advance')

    advance(.5)
    body = Articulation(str(root.GetPath()))
    can = RigidPrim(can_path)
    wrist = RigidPrim(str(link5.GetPath()))
    fingers = [RigidPrim(str(next(p for p in prims if p.GetName() == f'gripper_{s}_link'
                                  and p.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath())) for s in ('left', 'right')]
    controls = body.get_dof_indices(JOINTS)
    right = body.get_dof_indices('gripper_right_joint')
    wheels = body.get_dof_indices(['wheel_left_joint', 'wheel_right_joint'])
    home_p, home_q = [v.numpy().copy() for v in body.get_world_poses()]
    zeros = np.zeros_like(body.get_dof_positions().numpy())
    dt = 1. / args.fps
    summary = []
    t_start = time.time()
    for ep in range(args.episodes):
        # ---- randomize ----
        g = .5 if args.gray_floor else rng.uniform(.18, .55)
        tint = np.zeros(3) if args.gray_floor else rng.uniform(-.03, .03, 3)
        floor_rgb = np.clip(g + tint, 0, 1)
        floor_shader.GetInput('diffuseColor').Set(Gf.Vec3f(*floor_rgb.tolist()))
        floor_shader.GetInput('roughness').Set(float(rng.uniform(.4, .95)))
        dome.CreateIntensityAttr(float(rng.uniform(150, 800)))
        dome.CreateColorAttr(Gf.Vec3f(*np.clip(1 + rng.uniform(-.08, .08, 3), 0, 1).tolist()))
        sun.CreateIntensityAttr(float(rng.uniform(0, 1500)))
        sun_rot.Set(Gf.Vec3f(float(rng.uniform(-50, 50)), float(rng.uniform(-50, 50)), 0))
        if label_png and ep % 10 == 9:  # new label variant (shade, wave phase) every 10 episodes; never rewrite a file in use
            label_png = assets / f'can_label_{ep // 10 + 1:03d}.png'
            label_texture(label_png, rng)
            label_file.Set(str(label_png))
        mass = obj['mass'] if obj else float(rng.uniform(.011, .018))
        can_mass.GetMassAttr().Set(mass)
        r_can = rng.uniform(.225, .285)
        bearing = rng.uniform(-.38, .38)
        can_xy = np.array([J1_X + r_can * math.cos(bearing), r_can * math.sin(bearing)])
        spin = rng.uniform(-math.pi, math.pi)
        if obj and obj['spin'] == 'radial':  # carton: long side along the approach, 35 mm side between the jaws
            spin = bearing + rng.normal(0, .05) + math.pi * rng.integers(2)
        start = np.concatenate([PICK_VIEW_POSE + rng.normal(0, [.03, .02, .02, .02]), [GRIP_CLOSED]])
        # ---- reset ----
        body.set_world_poses(home_p, home_q)
        body.set_velocities([0.] * 3, [0.] * 3)
        dof = zeros.copy()
        # gripper: commands are real-robot units; the sim fingers move to the measured real jaw width
        dof[0, controls] = [*start[:4], grip_cmd_to_sim(GRIP_CLOSED)]
        dof[0, right] = grip_cmd_to_sim(GRIP_CLOSED)
        body.set_dof_positions(dof)
        body.set_dof_velocities(zeros)
        body.set_dof_position_targets([*start[:4], grip_cmd_to_sim(GRIP_CLOSED)], dof_indices=controls)
        body.set_dof_position_targets([grip_cmd_to_sim(GRIP_CLOSED)], dof_indices=right)
        body.set_dof_velocity_targets([0., 0.], dof_indices=wheels)
        can.set_world_poses([[*can_xy, .001]], [[math.cos(spin / 2), 0., 0., math.sin(spin / 2)]])
        can.set_velocities([0.] * 3, [0.] * 3)
        advance(.6)
        can_p0 = can.get_world_poses()[0].numpy()[0].astype(float)
        teacher = Teacher(start[:4], can_p0[:2], rng, top_grasp_height(body_top, rng) if obj else None)
        epdir = args.output / 'episodes' / f'ep_{ep:05d}'
        (epdir / 'rgb').mkdir(parents=True, exist_ok=True)
        states, actions, stamps = [], [], []
        max_lift = 0.
        n_steps = int(round(teacher.duration * args.fps))
        for k in range(n_steps):
            t = k * dt
            frame = np.asarray(rgb.get_data())
            if frame.shape[:2] != (H, W):
                raise RuntimeError('missing camera frame')
            Image.fromarray(frame[:, :, :3]).save(epdir / 'rgb' / f'{k:03d}.jpg', quality=92)
            if k == 0 or (args.depth_every and k % args.depth_every == 0):
                d = np.nan_to_num(np.asarray(depth.get_data(), dtype=np.float32), posinf=0.)
                Image.fromarray(np.clip(d * 1000, 0, 65535).astype(np.uint16)).save(epdir / f'depth_{k:03d}.png')
            if args.overview:
                (epdir / 'overview').mkdir(exist_ok=True)
                Image.fromarray(np.asarray(over_rgb.get_data())[:, :, :3]).save(epdir / 'overview' / f'{k:03d}.jpg',
                                                                              quality=85)
            q = body.get_dof_positions(dof_indices=controls).numpy()[0].astype(float)
            q[4] = grip_sim_to_cmd(q[4])
            target = teacher.target(t + dt)
            states.append(q)
            actions.append(target)
            stamps.append(t)
            g_sim = float(grip_cmd_to_sim(target[4]))
            body.set_dof_position_targets([*target[:4], g_sim], dof_indices=controls)
            body.set_dof_position_targets([g_sim], dof_indices=right)
            advance(dt)
            max_lift = max(max_lift, float(can.get_world_poses()[0].numpy()[0, 2] - can_p0[2]))
        can_p1 = can.get_world_poses()[0].numpy()[0].astype(float)
        tips = np.mean([f.get_world_poses()[0].numpy()[0] for f in fingers], axis=0)
        lifted = can_p1[2] - can_p0[2]
        held = bool(lifted > .035 and np.linalg.norm(can_p1[:2] - tips[:2]) < .07)
        wp, wq = [v.numpy()[0].astype(float) for v in wrist.get_world_poses()]
        T_wrist = np.eye(4)
        T_wrist[:3, :3], T_wrist[:3, 3] = quat_wxyz_to_matrix(wq), wp
        np.savez_compressed(epdir / 'data.npz', state=np.array(states, np.float32),
                            action=np.array(actions, np.float32), timestamp=np.array(stamps, np.float32))
        meta = dict(episode=ep, success=held, task=task, object=args.object or 'drawn_can', object_usd=usd,
                    gripper='real jaw width (grip_cmd_to_sim)', fps=args.fps, frames=n_steps,
                    joints=JOINTS, can_start=can_p0.tolist(), can_end=can_p1.tolist(), lifted_m=float(lifted),
                    max_lift_m=max_lift, can_spin_rad=spin, can_mass_kg=mass, can_r_from_joint1_m=r_can,
                    can_bearing_rad=bearing, grasp_height_m=teacher.z_grasp, grasp_pitch_rad=teacher.pitch,
                    ik_worst_cosine=teacher.worst_cos, start_pose=start.tolist(), floor_rgb=floor_rgb.tolist(),
                    label=label_png.name if label_png else None, camera_K=[FX, 0, CX, 0, FX, CY, 0, 0, 1],
                    link5_to_camera=L5_CAM.tolist(), end_wrist_pose=T_wrist.tolist())
        (epdir / 'meta.json').write_text(json.dumps(meta, indent=1))
        summary.append(dict(episode=ep, success=held, lifted_m=float(lifted), r=r_can, bearing=bearing))
        ok = sum(s['success'] for s in summary)
        print(f'CAN_EPISODE {ep} success={held} lifted={lifted:.3f} ok={ok}/{ep + 1} '
              f'elapsed={time.time() - t_start:.0f}s', flush=True)
        (args.output / 'summary.json').write_text(json.dumps(dict(
            seed=args.seed, fps=args.fps, attempts=len(summary), successes=ok, urdf=str(args.urdf.resolve()),
            episodes=summary), indent=1))


try:
    main()
except BaseException:
    import traceback
    traceback.print_exc()
    app.close()
    raise
else:
    app.close()
