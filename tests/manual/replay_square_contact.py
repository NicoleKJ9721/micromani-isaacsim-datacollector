"""Short commissioning replay of a failed square pickup, without changing the published stage."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np

a=argparse.ArgumentParser()
a.add_argument('trial',type=Path);a.add_argument('out',type=Path)
a.add_argument('--hz',type=int,choices=(960,1920),default=1920)
a.add_argument('--rest-um',type=float,default=1.5)
a.add_argument('--overtravel-um',type=float,default=12.)
a.add_argument('--peg-collision',choices=('stage','convexHull'),default='stage')
args=a.parse_args()
sys.path.insert(0,str(Path.cwd()/'isaacsim_tools'))
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
try:
    import omni.usd
    from scipy.spatial.transform import Rotation
    from pxr import UsdGeom,UsdPhysics
    from isaacsim.core.api import World
    from isaacsim.core.prims import RigidPrim,Articulation
    from micromani_lerobot_schema import STAGE_PATH,ARTICULATION_ROOT
    from micromani_motion import drive_targets
    from micromani_robot_calibration import tcp
    from micromani_collect_isaac import get_dof_names,apply_control_action
    from micromani_error_injection import ErrorInjector,load_config
    from micromani_grip_sensing import create_finger_sensors
    from micromani_square_quality import configure_square_finger_contacts, held_square
    from micromani_square_finger_mesh import SquareFingerMeshes
    args.out.mkdir(parents=True,exist_ok=False)
    raw=args.trial/'raw'; e=json.loads((raw/'session.json').read_text())['episodes'][0]
    folder=raw/e['directory'];read=lambda filename:[json.loads(l) for l in (folder/filename).read_text().splitlines()]
    rows=read('frames.jsonl'); expert=read('expert.jsonl')
    # Begin just before contact with each finger 2.08 mm from the centreline.
    idx=next(i for i,(r,t) in enumerate(zip(rows,expert)) if t['phase']=='close' and r['action'][6]<.00208)
    start=rows[idx]; pose=expert[idx]
    peg_path=e['randomization']['peg']; width=pose['width_mm']
    ctx=omni.usd.get_context();ctx.open_stage(STAGE_PATH)
    for _ in range(40):app.update()
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
    if args.peg_collision != 'stage':
        mesh=stage.GetPrimAtPath(peg_path+'/Mesh')
        UsdPhysics.MeshCollisionAPI.Apply(mesh).GetApproximationAttr().Set(args.peg_collision)
    for path in configure_square_finger_contacts(stage):
        p=stage.GetPrimAtPath(path);p.GetAttribute('physxCollision:restOffset').Set(args.rest_um*1e-6)
        p.GetAttribute('physxCollision:contactOffset').Set((args.rest_um+2.)*1e-6)
    for i in (1,2):
        j=stage.GetPrimAtPath(f'/micromanipulator/joints/joint_finger{i}_left')
        UsdPhysics.DriveAPI.Get(j,'linear').GetMaxForceAttr().Set(.05)
    hz=args.hz
    world=World(stage_units_in_meters=1.,physics_dt=1/hz,rendering_dt=1/30)
    sensors=create_finger_sensors(dt=1/hz);world.reset()
    for sensor in sensors.values():
        sensor.initialize();sensor.add_raw_contact_data_to_frame()
    def body(path):
        view=RigidPrim(path,reset_xform_properties=False,prepare_contact_sensors=False)
        view.initialize();return view
    peg=body(peg_path);block=body('/World/TableParts/block_1')
    finger1=body('/micromanipulator/link_finger1_left');finger2=body('/micromanipulator/link_finger2_left')
    def set_pose(view,matrix):
        m=np.array(matrix);quat=Rotation.from_matrix(m[:3,:3]).as_quat()[[3,0,1,2]]
        view.set_world_poses(m[None,:3,3].astype(np.float32),quat[None].astype(np.float32))
        view.set_velocities(np.zeros((1,6),np.float32))
    set_pose(peg,pose['peg_pose_m']);set_pose(block,pose['block_pose_m'])
    robot=Articulation(ARTICULATION_ROOT);robot.initialize();indices={n:i for i,n in enumerate(get_dof_names(robot))}
    apply_control_action(robot,indices,start['measured_state'])
    error_seed=e.get('errorInjection',{}).get('seed',e['randomization']['seed'])
    errors=ErrorInjector(load_config(),error_seed)
    for r in rows[:idx+1]:
        errors.on_target(r['action']);errors.physical(r['action'])
    q=np.array(start['action']); q[6]=start['measured_state'][6]
    checker=SquareFingerMeshes.from_stage(stage,peg_path)
    batch=[];nsteps=0;states={};phase='settle';hits={}
    def check():
        global nsteps,hits
        if not batch:return
        first=nsteps-len(batch)+1
        result=checker.intersections(batch)
        hits={k:[first+i for i in v] for k,v in result.items() if v}
        if hits:
            np.savez_compressed(args.out/'square_contact_failure.npz',poses=np.array(batch),first_physics_step=first,physics_hz=hz)
            raise ValueError('finger_mesh_intersection')
        batch.clear()
    def motion(end,duration):
        global q,nsteps
        begin=q.copy(); steps=max(1,round(hz*duration))
        for i in range(1,steps+1):
            u=i/steps; q=begin+(end-begin)*(u**3*(10+u*(-15+6*u)))
            drive_targets(robot,indices,errors.physical(q));world.step(render=False)
            poses=[v.get_world_poses() for v in (peg,finger1,finger2)]
            batch.append([np.r_[p[0],rot[0]] for p,rot in poses]);nsteps+=1
            if len(batch)==32:check()
        check()
    def measure():
        pts=[];forces=[]
        for i in (1,2):
            c=[r for r in sensors['left',i].get_current_frame()['contacts']
               if peg_path in (r['body0'],r['body1']) and np.linalg.norm(r['impulse'])>0]
            pts.append([r['position'] for r in c]);forces.append(sum(float(np.linalg.norm(r['impulse']))*hz for r in c))
        pp,pq=peg.get_world_poses(); _,fq=finger1.get_world_poses()
        m=np.eye(4); m[:3,:3]=Rotation.from_quat(pq[0][[1,2,3,0]]).as_matrix();m[:3,3]=pp[0]
        tipaxis=Rotation.from_quat(fq[0][[1,2,3,0]]).as_matrix()[:,0]
        state=held_square(m,tipaxis,pts);state.update(finger_force_N=forces,z_mm=float(pp[0,2])*1000)
        states[phase]=state;print(phase,state,flush=True)
        return state
    passed=False;failure=None
    try:
        motion(q,.25); initial=measure()['z_mm']
        phase='closed'; end=q.copy();end[6]=width*.0005-args.overtravel_um*1e-6
        motion(end,1.875*abs(end[6]-q[6])*1000/.12);motion(q,.3)
        if not measure()['passed']:raise ValueError('bilateral_grip_or_exposure')
        phase='lifted'; tip=lambda v:tcp(v,'left')[:3,3]
        jac=np.column_stack([(tip(q+np.eye(14)[i]*1e-5)-tip(q))/1e-5 for i in (0,1,2)])
        end=q.copy();end[:3]+=np.linalg.solve(jac,[0,0,.003])
        motion(end,1.875*3./.9);motion(q,.3)
        final=measure();rise=final['z_mm']-initial
        passed=bool(final['passed'] and 2.8<=rise<=3.2)
        if not passed:failure='slip_or_exposure_on_lift'
    except ValueError as exc:
        if str(exc) not in ('finger_mesh_intersection','bilateral_grip_or_exposure'):raise
        failure=str(exc)
    result=dict(passed=passed, failure=failure,phase=phase,states=states,hz=hz,drive_cap_N=.05,
                rest_um=args.rest_um,overtravel_um=args.overtravel_um,peg_collision=args.peg_collision,terminal_jaw_speed_cap_mm_s=.12,
                checked_steps=nsteps,mesh_hits=hits,source_frame=idx,source_trial=str(args.trial),
                kind='square_contact_replay',accepted_demonstrations=0)
    (args.out/'result.json').write_text(json.dumps(result,indent=2))
    print('CONTACT_REPLAY',json.dumps(result),flush=True)
finally:
    app.close()
