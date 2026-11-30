"""Evaluate a frozen HF policy using simulated D435 RGB and physical cube poses."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import subprocess
import sys

import numpy as np

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('scene', type=Path)
parser.add_argument('checkpoint', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--layouts', type=int, default=4)
parser.add_argument('--decisions', type=int, default=48)
parser.add_argument('--seed', type=int, default=41)
parser.add_argument('--controller', choices=['vla','teacher','color','baseline'], default='vla')
parser.add_argument('--parent-vla',type=Path,help='Original HF VLA checkpoint used by the color adapter')
parser.add_argument('--target', choices=['red','blue'], help='Run only the requested cube color')
parser.add_argument('--show', action='store_true', help='Open the Isaac Sim viewport')
parser.add_argument('--record-frames', action='store_true', help='Save the RGB frame at each policy step')
parser.add_argument('--x-range', type=float, nargs=2, metavar=('LOW','HIGH'),
                    help='Cube start x range in metres for every controller (overrides per-controller defaults)')
parser.add_argument('--y-range', type=float, nargs=2, metavar=('LOW','HIGH'),
                    help='Cube |y| offset range in metres for every controller (overrides per-controller defaults)')
parser.add_argument('--base-noise', type=float, nargs=2, default=(0.,0.), metavar=('METRES','DEGREES'),
                    help='Uniform chassis parking error per trial: +-x/y metres and +-yaw degrees')
parser.add_argument('--goal-clearance', type=float, metavar='METRES',
                    help='Resample layouts until every cube footprint is at least this far from the goal pad edge')
parser.add_argument('--max-other-move', type=float, metavar='METRES',
                    help='Count a trial as failed when the non-selected cube slides farther than this')
parser.add_argument('--place-pitch', type=lambda v: v if v == 'auto' else float(v), default=.68,
                    help="Teacher tool pitch (rad) while lowering onto the goal, or 'auto' for the steepest reachable one")
parser.add_argument('--release-open', type=float,
                    help='Teacher opens the fingers only this far (m) at release, fully once lifted clear')
parser.add_argument('--paraphrase', action='store_true',
                    help='Draw each trial instruction from learning/instructions.py (English and Korean)')
args = parser.parse_args()
if args.paraphrase and args.controller == 'color':
    parser.error('--paraphrase needs a controller that reads free text (the color controller parses red/blue)')
if args.controller == 'color' and args.parent_vla is None:
    parser.error('--controller color requires --parent-vla')
if min(args.layouts, args.decisions) < 1:
    parser.error('layouts and decisions must be positive')
args.output = args.output.resolve()
args.output.mkdir(parents=True, exist_ok=False)
root = Path(__file__).resolve().parents[1]
from isaacsim import SimulationApp
app = SimulationApp({'headless': not args.show, 'width': 640, 'height': 480})
import omni.replicator.core as rep
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from PIL import Image
from pxr import Gf, UsdGeom, UsdPhysics

sys.path.insert(0, str(root / 'learning'))
from actions import HIGH, JOINTS, LOW
from instructions import canonical as canonical_instruction, sample as sample_instruction

TABLE = .040
SIDE = .020
GOAL = np.array([.254, .008])
PAD = .052
COLORS = {'red': (.90,.025,.025), 'blue': (.015,.06,.95)}
DT = .25


def box(stage, name, xyz, size, color, dynamic=False):
    cube = UsdGeom.Cube.Define(stage, '/World/Eval' + name)
    cube.CreateSizeAttr(1.)
    cube.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    cube.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    if dynamic:
        UsdPhysics.RigidBodyAPI.Apply(cube.GetPrim())
        UsdPhysics.MassAPI.Apply(cube.GetPrim()).CreateMassAttr(.008)
    return str(cube.GetPath())


def position(body):
    return body.get_world_poses()[0].numpy()[0].astype(float)


def fingertips(fingers):
    out = []
    for finger in fingers:
        p, q = finger.get_world_poses()
        w, x, y, z = q.numpy()[0]
        axis = np.array([1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y)])
        out.append(p.numpy()[0] + .0443*axis)
    return np.mean(out, axis=0)


def layouts():
    rng = np.random.default_rng(args.seed)
    for index in range(args.layouts):
        y = rng.uniform(.020, .026) if args.controller == "vla" else rng.uniform(.032,.037)
        sign = 1 if index % 2 else -1
        xs = rng.uniform(.202,.221,2)
        if args.controller == 'teacher':
            xs = rng.uniform(.202,.211,2) + rng.integers(0,2,2)*.017
        elif args.controller in ('color','baseline'):
            xs = rng.uniform(.213,.217,2)
        for _ in range(1000):
            if args.y_range:
                y = rng.uniform(*args.y_range)
            if args.x_range:
                xs = rng.uniform(*args.x_range, 2)
            starts = {c: np.array([x, s*y+.010, TABLE+SIDE/2+.002])
                      for c,s,x in zip(COLORS,(sign,-sign),xs)}
            if args.goal_clearance is None or min(goal_gap(p) for p in starts.values()) >= args.goal_clearance:
                break
        else:
            raise RuntimeError('No layout satisfies --goal-clearance inside the given ranges')
        yield starts


def goal_gap(xyz):
    """Distance from a cube footprint to the goal pad edge (negative when they overlap)."""
    return float(np.max(np.abs(np.asarray(xyz[:2]) - GOAL)) - PAD/2 - SIDE/2)



def parked_pose(home_p, home_q, rng):
    """Shift and turn the chassis from its home pose to model a parking error."""
    metres, degrees = args.base_noise
    dx, dy = rng.uniform(-metres, metres, 2) if metres > 0 else (0., 0.)
    dyaw = math.radians(rng.uniform(-degrees, degrees)) if degrees > 0 else 0.
    p = np.array(home_p, dtype=float).reshape(-1, 3).copy()
    p[:, 0] += dx
    p[:, 1] += dy
    # Quaternions are (w, x, y, z); left-multiply by a world-z rotation.
    cw, sz = math.cos(dyaw/2), math.sin(dyaw/2)
    q = np.array(home_q, dtype=float).reshape(-1, 4).copy()
    w, x, y, z = q.T
    q = np.stack([cw*w - sz*z, cw*x - sz*y, cw*y + sz*x, cw*z + sz*w], axis=1)
    return p, q, dict(dx_m=float(dx), dy_m=float(dy), dyaw_deg=math.degrees(dyaw))


def heading(body):
    w, x, y, z = body.get_world_poses()[1].numpy()[0]
    return math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))


def inspect_pose(cubes, fingers):
    return {c: position(b) for c, b in cubes.items()}, fingertips(fingers)


def predict(worker, frame_path, state, instruction):
    observation = dict(rgb=str(frame_path), state=state, instruction=instruction)
    worker.stdin.write(json.dumps(observation)+'\n')
    worker.stdin.flush()
    response = worker.stdout.readline()
    if not response:
        raise RuntimeError('Policy process exited before returning an action')
    return np.array(json.loads(response))


def run(worker):
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(args.scene.resolve())):
        raise RuntimeError('Could not open Isaac scene')
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    # The URDF's end_effector_link carries a 1 cm red debug box; the real arm has no such part
    # and it is a red distractor right next to the cubes, so keep it out of the camera.
    # The importer merges the fixed end_effector_link into link5, so its box shows up as link5/box.
    markers = [p for p in prims if p.IsA(UsdGeom.Cube) and (p.GetName() == 'end_effector_link'
               or str(p.GetPath()).endswith('/link5/box'))]
    if not markers:
        raise RuntimeError('End-effector debug box not found; check the robot USD layout')
    for p in markers:
        UsdGeom.Imageable(p).MakeInvisible()
    robot_root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    camera = next(p for p in prims if p.GetName() == 'sensor_color')
    UsdGeom.Camera(camera).CreateClippingRangeAttr(Gf.Vec2f(.01,100.))
    box(stage, 'Table', (.237,0,TABLE/2), (.158,.17,TABLE), (.38,.38,.38))
    box(stage, 'Goal', (*GOAL,TABLE+.0005), (PAD,PAD,.001), (.03,.85,.08))
    paths = {c: box(stage, c, (.21,.025 if c=='red' else -.025,TABLE+.014),
                    (SIDE,)*3, color, True) for c,color in COLORS.items()}
    # Every controller gets the same fingertip liners and joint drives for a fair comparison.
    # Removable high-friction fingertip liners for the 20 mm blocks.
    from pxr import UsdShade
    material = UsdShade.Material.Define(stage,'/World/FingerRubber')
    friction = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    friction.CreateStaticFrictionAttr(1.2)
    friction.CreateDynamicFrictionAttr(1.0)
    for side, sign in [('left',1),('right',-1)]:
        link = next(p for p in prims if p.GetName()==f'gripper_{side}_link' and p.HasAPI(UsdPhysics.RigidBodyAPI))
        pad = UsdGeom.Cube.Define(stage,str(link.GetPath())+'/FingerPad')
        pad.CreateSizeAttr(1.)
        pad.AddTranslateOp().Set(Gf.Vec3d(.055,-sign*.002,0))
        pad.AddScaleOp().Set(Gf.Vec3f(.021,.016,.016))
        pad.CreateDisplayColorAttr([Gf.Vec3f(.12)])
        UsdPhysics.CollisionAPI.Apply(pad.GetPrim())
        UsdShade.MaterialBindingAPI.Apply(pad.GetPrim()).Bind(material,materialPurpose='physics')
    for joint in prims:
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in JOINTS[:4]:
            drive = UsdPhysics.DriveAPI.Apply(joint,'angular')
            # USD angular drive coefficients are specified per degree.
            drive.CreateStiffnessAttr(1.75)
            drive.CreateDampingAttr(.085)
    # The importer supplies a Newton mimic relation, but separate PhysX DOFs.
    for j in prims:
        if j.GetName() in ('gripper_left_joint','gripper_right_joint') and j.IsA(UsdPhysics.PrismaticJoint):
            drive = UsdPhysics.DriveAPI.Apply(j,'linear')
            drive.CreateStiffnessAttr(1200.)
            drive.CreateDampingAttr(12.)
    product = rep.create.render_product(str(camera.GetPath()), (640,480))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb')
    rgb.attach(product)
    clock = omni.timeline.get_timeline_interface()
    clock.set_target_framerate(60)
    clock.play()

    def advance(seconds, sample=None):
        end = clock.get_current_time()+seconds
        for _ in range(math.ceil(seconds*240)+120):
            app.update()
            if sample is not None:
                sample()
            if clock.get_current_time() >= end-1e-6:
                return
        raise RuntimeError('Physics clock did not advance')

    advance(.5)
    body = Articulation(str(robot_root.GetPath()))
    fingers = [RigidPrim(str(next(p for p in prims if p.GetName()==f'gripper_{s}_link' and
                                  p.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath())) for s in ('left','right')]
    cubes = {c: RigidPrim(path) for c,path in paths.items()}
    controls = body.get_dof_indices(JOINTS)
    wheels = body.get_dof_indices(['wheel_left_joint','wheel_right_joint'])
    home_p, home_q = [v.numpy().copy() for v in body.get_world_poses()]
    home = np.zeros_like(body.get_dof_positions().numpy())
    frame_path = args.output / 'observation.png'
    results = []
    # Separate stream so adding parking noise leaves the cube layouts unchanged.
    park_rng = np.random.default_rng(args.seed + 7919)
    text_rng = np.random.default_rng(args.seed + 104729)
    if worker and json.loads(worker.stdout.readline()) != {'ready': True}:
        raise RuntimeError('Could not initialize policy')
    for layout, starts in enumerate(layouts()):
        for selected in ([args.target] if args.target else COLORS):
            other = next(c for c in COLORS if c != selected)
            trial = args.output / f'{layout:02d}-{selected}'
            trial.mkdir()
            park_p, park_q, parking = parked_pose(home_p, home_q, park_rng)
            body.set_world_poses(park_p, park_q)
            body.set_velocities([0.]*3,[0.]*3)
            body.set_dof_positions(home)
            body.set_dof_velocities(home)
            body.set_dof_position_targets([0.]*5,dof_indices=controls)
            body.set_dof_velocity_targets([0.,0.],dof_indices=wheels)
            for c,b in cubes.items():
                b.set_world_poses(starts[c].tolist(), [1.,0.,0.,0.])
                b.set_velocities([0.]*3,[0.]*3)
            advance(.5)
            initial, _ = inspect_pose(cubes, fingers)
            if any(np.linalg.norm(initial[c] - starts[c])>.008 for c in COLORS):
                raise RuntimeError('Cube did not settle on its intended start')
            instruction = sample_instruction(text_rng, selected) if args.paraphrase else canonical_instruction(selected)
            held = {c: False for c in COLORS}
            max_lift = dict.fromkeys(COLORS, 0.)
            stable = 0.
            prev = clock.get_current_time()
            def monitor():
                nonlocal prev, stable
                now = clock.get_current_time()
                poses, tip = inspect_pose(cubes, fingers)
                for c, xyz in poses.items():
                    dz = xyz[2]-initial[c][2]
                    max_lift[c] = max(max_lift[c], float(dz))
                    if dz >= .025 and np.linalg.norm(xyz-tip) <= .024:
                        held[c] = True
                xyz = poses[selected]
                linear, angular = cubes[selected].get_velocities()
                # Use the cube orientation to require its full XY footprint on the square.
                w,x,y,z = cubes[selected].get_world_poses()[1].numpy()[0]
                rx = [1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)]
                ry = [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)]
                half = .5*SIDE*np.abs([rx,ry]).sum(axis=1)
                inside = np.all(np.abs(xyz[:2]-GOAL)+half <= PAD/2)
                resting = (inside and abs(xyz[2]-(TABLE+.001+SIDE/2))<.003
                           and np.linalg.norm(linear.numpy()[0])<.012
                           and np.linalg.norm(angular.numpy()[0])<.2
                           and np.linalg.norm(tip-xyz)>.035)
                stable = stable + max(0.,now-prev) if held[selected] and resting else 0.
                prev = now
            out_of_view = False
            ik_max = 0.
            place_used = None
            with (trial/'trace.jsonl').open('w') as trace:
                for step in range(args.decisions):
                    pixels = np.asarray(rgb.get_data())
                    if pixels.shape[:2] != (480,640):
                        raise RuntimeError('Missing camera observation')
                    image = Image.fromarray(pixels[:,:,:3])
                    image.save(frame_path)
                    if args.record_frames:
                        image.save(trial/f'frame-{step:03d}.jpg', quality=92)
                    if args.controller == 'color' and step in (36,47,59,79):
                        image.save(trial/f'step-{step:02d}.jpg')
                    if step == 0:
                        image.save(trial/'start.png')
                        r,g,b = np.moveaxis(np.asarray(image, dtype=float),-1,0)
                        masks = [(r > 1.4*g) & (r > 1.4*b) & (r>40),
                                 (b > 1.4*r) & (b > 1.4*g) & (b>40),
                                 (g > 1.4*r) & (g > 1.4*b) & (g>40)]
                        if min(np.count_nonzero(mask) for mask in masks) < 50:
                            if not any(parking.values()):
                                raise RuntimeError(f'Objects or goal missing from RGB at {trial}')
                            # A parking error can push the cubes or goal out of view: score it as a failure.
                            out_of_view = True
                            break
                    q = body.get_dof_positions(dof_indices=controls).numpy()[0]
                    linear,angular = body.get_velocities()
                    state = [float(linear.numpy()[0,0]),float(angular.numpy()[0,2]),*q.tolist()]
                    if args.controller == 'teacher':
                        from color_teacher import teacher_action
                        ik = {}
                        action = teacher_action(step,initial[selected],GOAL,fingertips(fingers),q,heading(body),
                                                place_pitch=args.place_pitch,release_open=args.release_open,info=ik)
                        ik_max = max(ik_max, abs(ik['cosine']))
                        place_used = ik.get('place_pitch', args.place_pitch)
                        image.save(trial/f'{step:03d}.jpg', quality=90)
                    elif args.controller == 'color':
                        if step == 0:
                            trajectory = predict(worker, frame_path, state, instruction)
                            if trajectory.shape != (args.decisions,7):
                                raise ValueError('Rollout horizon must equal the trained trajectory length')
                        action = trajectory[step]
                    else:
                        action = predict(worker, frame_path, state, instruction)
                    if action.shape != (7,) or not np.isfinite(action).all() or np.any(np.abs(action[:2])>1e-5):
                        raise ValueError('Expected a finite parked-base policy action')
                    limit = np.array([.35]*4+[.012])*DT
                    target = q+np.clip(np.clip(action,LOW,HIGH)[2:]-q,-limit,limit)
                    body.set_dof_position_targets(target.tolist(),dof_indices=controls)
                    if 'gripper_right_joint' in body.dof_names:
                        body.set_dof_position_targets([target[-1]],dof_indices=body.get_dof_indices('gripper_right_joint'))
                    advance(DT, monitor)
                    poses, tip = inspect_pose(cubes, fingers)
                    trace.write(json.dumps(dict(step=step, time=prev, state=state, action=action.tolist(),
                        applied=target.tolist(), cubes={c:v.tolist() for c,v in poses.items()},
                        fingertips=tip.tolist(), stable_s=stable))+'\n')
                advance(.5, monitor)
            final, _ = inspect_pose(cubes, fingers)
            other_move = float(np.linalg.norm(final[other][:2] - initial[other][:2]))
            disturbed = args.max_other_move is not None and other_move > args.max_other_move
            Image.fromarray(np.asarray(rgb.get_data())[:,:,:3]).save(trial/'end.png')
            result = dict(layout=layout, instruction=instruction, selected=selected,
                          initial={c:v.tolist() for c,v in initial.items()}, goal=GOAL.tolist(), parking=parking, out_of_view=out_of_view,
                          final={c:v.tolist() for c,v in final.items()}, max_lift_m=max_lift,
                          picked=held[selected], wrong_pick=held[other], stable_s=stable,
                          other_move_m=other_move, disturbed=disturbed, teacher_ik_max_cosine=ik_max, teacher_place_pitch=place_used,
                          success=bool(stable>=.499 and not held[other] and not disturbed))
            results.append(result)
            (trial/'result.json').write_text(json.dumps(result,indent=2))
            print('PICK_PLACE_TRIAL',layout,selected,result['success'],flush=True)
    count = sum(r['success'] for r in results)
    report = dict(controller=args.controller, checkpoint_sha256=hashlib.sha256(args.checkpoint.read_bytes()).hexdigest() if args.controller != 'teacher' else None,
                  seed=args.seed, decisions=args.decisions, base_noise=list(args.base_noise),
                  x_range=args.x_range, y_range=args.y_range, goal_clearance=args.goal_clearance,
                  max_other_move=args.max_other_move, place_pitch=args.place_pitch, release_open=args.release_open, trials=len(results), successes=count,
                  success_rate=count/len(results), picked=sum(r['picked'] for r in results), results=results)
    (args.output/'results.json').write_text(json.dumps(report,indent=2)+'\n')
    print('PICK_PLACE_RESULT',count,'/',len(results),flush=True)


try:
    env = os.environ.copy()
    # Kit modifies Python and shared library paths. Use the original training environment.
    env['PYTHONPATH'] = env.get('WAFFLE_LEARNING_DEPS', str(root.parent/'.learning-deps'))
    env.pop('PYTHONHOME', None)
    env['LD_LIBRARY_PATH'] = env.get('WAFFLE_WORKER_LD_LIBRARY_PATH','')
    python = env.get('ISAAC_LAB_PYTHON', str(Path.home()/'IsaacLab/.venv/bin/python'))
    if args.controller == 'teacher':
        run(None)
    else:
        command = [python,str(root/'learning/pick_place_worker.py'),str(args.checkpoint.resolve())]
        if args.controller == 'color':
            command.append(str(args.parent_vla.resolve()))
        with subprocess.Popen(command,
                              stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True,env=env) as worker:
            try:
                run(worker)
            finally:
                worker.stdin.close()
                worker.terminate()
except BaseException:
    import traceback
    traceback.print_exc()
    app.close(exit_code=1)
    raise
else:
    app.close()
