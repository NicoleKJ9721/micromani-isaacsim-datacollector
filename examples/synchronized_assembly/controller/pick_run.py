"""Record native RGB and wrist/finger observations from the material table episode."""
from pathlib import Path
import os,sys,json
import numpy as np
root=Path.cwd()
sys.path.insert(0,str(root/'isaacsim_tools'))
from isaacsim import SimulationApp
app=SimulationApp({'headless':True,'renderer':'RaytracedLighting'})
try:
    import omni.usd
    from PIL import Image
    from pxr import UsdGeom,Gf
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from isaacsim.sensors.camera import Camera
    from micromani_lerobot_schema import ARTICULATION_ROOT,CAMERA_SPECS,DEFAULT_HOME_ACTION,STAGE_PATH
    from micromani_collect_isaac import apply_control_action,get_control_state,get_dof_names,read_force_torque
    from micromani_grip_sensing import create_finger_sensors,read_grip_sensors
    from micromani_configure_cameras import camera_matrix
    from micromani_motion import JointMotion,drive_targets
    out=Path(os.environ['OUT']);out.mkdir(parents=True,exist_ok=False)
    ctx=omni.usd.get_context()
    scene_path=Path(STAGE_PATH).expanduser().resolve()
    if not ctx.open_stage(str(scene_path)):
        raise RuntimeError(f'cannot open stage: {scene_path}')
    scene_id=str(scene_path.relative_to(root)) if scene_path.is_relative_to(root) else str(scene_path)
    stage=ctx.get_stage();stage.SetEditTarget(stage.GetSessionLayer())
    wlt_tray=bool(stage.GetRootLayer().customLayerData.get('wltTray'))
    world=World(stage_units_in_meters=1.,physics_dt=1/960,rendering_dt=1/30)
    from pxr import UsdPhysics
    for n in (1,2):
        for side,cap in [('left',.010),('right',.055)]:
            joint=stage.GetPrimAtPath(f'/micromanipulator/joints/joint_finger{n}_{side}')
            limit=UsdPhysics.DriveAPI.Get(joint,'linear').GetMaxForceAttr()
            print('GRIP_DRIVE',side,n,limit.Get(),cap,flush=True)
            limit.Set(cap)
    fingers=create_finger_sensors(dt=1/30);world.reset()
    for sn in fingers.values():sn.initialize()
    robot=Articulation(ARTICULATION_ROOT);robot.initialize()
    names=get_dof_names(robot);idx={n:i for i,n in enumerate(names)}
    sys.path.insert(0,str(Path(__file__).resolve().parent))
    from table_vision import tabletop,fit_wrist_rim,wlt_pocket_candidates
    from table_motion import downward_options
    from micromani_clearance import PlatformClearance
    from micromani_robot_calibration import tcp
    q=np.array(DEFAULT_HOME_ACTION)
    q[[0,1,2,5,6,7,8,9,12,13]]=[.001,.039,.001,-np.pi/2,.004,.001,.031,.001,-np.pi/2,.004]
    q[[4,11]]=np.deg2rad([4.,-4.])
    clearance=PlatformClearance.from_stage(stage);clearance.check(q,q)
    motion=JointMotion(q,clearance)
    apply_control_action(robot,idx,q)
    cams={};focal={};mounts={}
    for n,cfg in CAMERA_SPECS.items():
        c=Camera(prim_path=cfg['prim_path'],resolution=(640,480),frequency=30);c.initialize();cams[n]=c
        cam=UsdGeom.Camera(stage.GetPrimAtPath(cfg['prim_path']))
        focal[n]=640*cam.GetFocalLengthAttr().Get()/cam.GetHorizontalApertureAttr().Get()
        local=np.asarray(UsdGeom.Xformable(cam.GetPrim()).GetLocalTransformation())
        mounts[n]=local.T
        (out/n).mkdir()
    assert set(cams)=={'left_wrist','right_wrist','global'}
    from micromani_robot_calibration import frames
    def calib(n):
        if n=='global':return mounts[n].T
        side=n.split('_')[0]
        return (frames(q)['link6_'+side]@mounts[n]).T
    def tick():
        for j in range(32):
            drive_targets(robot,idx,motion.step(1/960,get_control_state(robot,names)));world.step(render=False)
        world.render()
    for _ in range(10):tick()
    sides_held=set();miss={'left':0,'right':0};latest_ft=None
    stream=(out/'sensors.jsonl').open('w',buffering=1);i=0;imgs={};grip={};baseline=None
    def sample(phase):
        global i,imgs,grip,baseline,latest_ft
        tick();t=world.current_time
        for attempt in range(10):
            synced=all(abs(c.get_current_frame()['rendering_time']-t)<1e-6 for c in cams.values())
            if synced:
                imgs={n:np.asarray(c.get_rgba())[:,:,:3].copy() for n,c in cams.items()}
                if all(im.std()>2 for im in imgs.values()):break
            world.render()
        else:
            for n,im in imgs.items():Image.fromarray(im).save(out/(n+'_unavailable.png'))
            raise RuntimeError(f'camera unavailable at {phase} frame {i}: {[(n,float(im.std())) for n,im in imgs.items()]}')
        for n,im in imgs.items():
            Image.fromarray(im).save(out/n/f'{i:05d}.jpg',quality=93)
        w,_=read_force_torque(robot,idx,'HKVL-36A');grip=read_grip_sensors(fingers)
        ft=np.array([w[n]['wrench'] for n in ('left_wrist','right_wrist')])
        latest_ft=ft.copy()
        if baseline is None:baseline=ft.copy()
        delta=ft-baseline
        stream.write(json.dumps(dict(i=i,t=t,phase=phase,joints=list(map(float,get_control_state(robot,names))),grip=grip,wrist=w,force_delta=delta.tolist(),
            stamps={n:c.get_current_frame()['rendering_time'] for n,c in cams.items()}))+'\n')
        if i%15==0:print('FRAME',i,phase,[round(grip[n]['grip_force_n']*1000,1) for n in ('left','right')],flush=True)
        i+=1
        for side in sides_held:
            miss[side]=0 if grip[side]['bilateral_contact'] else miss[side]+1
            if miss[side]>=3:raise RuntimeError('three consecutive frames lost contact: '+side)
        if any(v['saturated'] for v in w.values()) or not np.isfinite(ft).all():raise RuntimeError('invalid wrench')
    def hold(phase,count):
        for _ in range(count):sample(phase)
    def move(phase,target,seconds):
        global q,motion
        motion=JointMotion(q,clearance);motion.submit(target);motion.duration=max(seconds,motion.duration)
        q=target.copy();hold(phase,int(np.ceil(motion.duration*30))+7)
    def localize():
        if wlt_tray:
            obs={n:wlt_pocket_candidates(tabletop(imgs[n],calib(n),focal[n],
                                                   table_z=.198,table_y=-.093)) for n in imgs}
        else:
            obs={n:tabletop(imgs[n],calib(n),focal[n]) for n in imgs}
        print('VISION', {n:{k:[np.round(x[1][:2]*1000,2).tolist() for x in v] for k,v in d.items()} for n,d in obs.items()},flush=True)
        return obs
    def choose(obs):
        left=obs['global']['gold'];right=obs['global']['sleeve']
        if not left or not right:raise RuntimeError('missing table targets in global RGB')
        l=min(left,key=lambda o:o[1][0])[1]
        r=max(right,key=lambda o:o[1][0]+.10*abs(o[1][1]-l[1]))[1]
        return np.stack([l,r])
    def refine(xy,obs):
        v=xy.copy()
        for j,(kind,side) in enumerate((('gold','left_wrist'),('sleeve','right_wrist'))):
            ms=[]
            for n in (side,'global'):
                options=obs[n][kind]
                if not options:continue
                d=min(options,key=lambda row:np.linalg.norm(row[1][:2]-xy[j,:2]))[1][:2]-xy[j,:2]
                if np.linalg.norm(d)<.0015:ms.append(d)
            if not ms:raise RuntimeError('target lost before close: '+kind)
            v[j,:2]+=np.mean(ms,axis=0)
        return v
    def half_target(points,side,z):
        j=0 if side=='left' else 1;off=7*j
        xyz=points[j].copy();xyz[2]=z
        # Retain the preflighted downward attitude while solving only the three slides.
        pose=tcp(q,side); jac=[]
        for k in range(off,off+3):
            v=q.copy();v[k]+=.0001
            jac.append((tcp(v,side)[:3,3]-pose[:3,3])/.0001)
        target=q[off:off+7].copy()
        target[:3]+=np.linalg.solve(np.array(jac).T,xyz-pose[:3,3])
        if any(target[:3]<0) or any(target[:3]>[.075,.05,.075]):
            raise RuntimeError('optically located target outside slide travel: '+side)
        return target
    def pair(points,z):
        return np.r_[half_target(points,'left',z[0]),half_target(points,'right',z[1])]
    sides=('left','right')
    parts=('gold','sleeve')
    hold('Table observation',12)
    for n,img in imgs.items():Image.fromarray(img).save(out/(n+'_initial.png'))
    obs=localize();points=refine(choose(obs),obs)
    if not wlt_tray and (points[0,0]>-.020 or points[1,0]<.020):
        raise RuntimeError('outer supply lanes not both visible in global RGB')
    move('Parallel approach',pair(points,[.2104,.2104]),.70)
    obs=localize()
    for j,(side,part) in enumerate(zip(sides,parts)):
        corrections=[]
        for view in ('global',side+'_wrist'):
            differences=[v[1][:2]-points[j,:2] for v in obs[view][part]]
            if differences:
                d=min(differences,key=np.linalg.norm)
                if np.linalg.norm(d)<.0015:corrections.append(d)
        if corrections:points[j,:2]+=np.mean(corrections,axis=0)
    move('Parallel descent',pair(points,[.2024,.2024]),.50)
    heights=[.19983,.20045]
    move('Enter both grooves',pair(points,heights),.30)
    done=[False,False]
    for k in range(3):
        target=q.copy()
        for j,(side,part) in enumerate(zip(sides,parts)):
            if done[j]:continue
            cam=side+'_wrist'
            estimate=fit_wrist_rim(imgs[cam],calib(cam),focal[cam],points[j,:2],part)
            if estimate is None:raise RuntimeError('unobservable wrist rim: '+side)
            shift=estimate[1]-points[j,:2]
            print('RIM',side,k,shift.tolist(),estimate[2],flush=True)
            done[j]=np.linalg.norm(shift)<.00007
            if not done[j]:
                points[j,:2]+=.85*np.clip(shift,-.0014,.0014)
                target[7*j:7*j+7]=half_target(points,side,heights[j])
        if all(done):break
        move('Independent wrist alignment',target,.24)
    target=q.copy();target[[6,13]]=[.00080,.00178]
    move('Parallel clamp',target,.58);hold('Parallel clamp',6)
    for side in sides:
        if not grip[side]['bilateral_contact']:raise RuntimeError('no bilateral grip on '+side)
    hold('Grips settling',12)
    steps=(.00025,.00050,.00125,.003)
    for step in steps:
        target=q.copy();target[[2,9]]-=step
        move('Parallel lift',target,.52)
        for side in sides:
            if not grip[side]['bilateral_contact']:raise RuntimeError('lift lost '+side)
    hold('Check both grasps',8)
    sides_held.update(sides)
    target=q.copy();target[[2,9]]=.001;move('Raise both arms',target,.80)
    target=q.copy();target[[0,7]]=.001;move('Separate both arms',target,.64)
    target=q.copy();target[[1,8]]=[.049,0.];move('Transfer both arms',target,.70)
    target=q.copy();target[[4,5,11,12]]=0.;move('Turn both horizontal',target,1.)
    target=q.copy();target[[0,1,2,7,8,9]]=[.019,.023,.029,.017,.023,.029]
    move('Face parts',target,1.)
    print('LIFT_CONTACT_OK',flush=True)
    import assembly_steps,continue_feed,flange_travel,importlib,time
    args=(lambda:q,move,hold,lambda:(imgs,latest_ft,grip),lambda n:(calib(n),focal[n]),out)
    action=assembly_steps.insert
    while True:
        try:
            depth=action(*args)
            break
        except RuntimeError as error:
            if not all(g['bilateral_contact'] for g in grip.values()):raise
            print('CONTROL_HOLD',str(error),flush=True)
            (out/'hold_reason.txt').write_text(str(error))
            for _ in range(900):
                signal=out/'retry_sensor_control'
                if signal.exists():
                    signal.unlink()
                    importlib.invalidate_caches()
                    for module in (flange_travel,continue_feed,assembly_steps):
                        source=Path(module.__file__)
                        exec(compile(source.read_text(),str(source),'exec'),module.__dict__)
                    action=assembly_steps.insert
                    break
                time.sleep(2)
            else:raise

    (out/'completed.json').write_text(json.dumps(dict(frames=i,table_scene=scene_id,visual_depth_m=depth,source='three RGB, two wrists and four fingers')))
    stream.close()
except BaseException:
    import traceback
    traceback.print_exc()
    print('RUN_FAILED',flush=True)
finally:app.close()
