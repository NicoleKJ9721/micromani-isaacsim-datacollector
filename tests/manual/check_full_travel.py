"""Headless full-travel CAD sweep and physics endpoint regression for the assembly scene."""
from pathlib import Path
import os,json,sys
import numpy as np
ROOT=Path.cwd()
sys.path.insert(0,str(ROOT/'isaacsim_tools'))
from isaacsim import SimulationApp
app=SimulationApp({'headless':True})
try:
 import omni.usd
 from pxr import PhysxSchema
 from isaacsim.core.api import World
 from isaacsim.core.prims import Articulation
 from micromani_clearance import PlatformClearance
 from micromani_lerobot_schema import CONTROL_ORDER,JOINT_LIMITS,DEFAULT_HOME_ACTION,ARTICULATION_ROOT,GRIPPER_MAP
 from micromani_collect_isaac import get_dof_names,get_control_state,apply_control_action
 from micromani_motion import JointMotion,drive_targets
 out=Path(os.environ.get('OUT','outputs/full_range_check')).resolve();base=Path(os.environ.get('STAGE', ROOT/'outputs/assembly_physics/micromani_assembly.usda')).resolve()
 out.mkdir(parents=True,exist_ok=True)
 assert omni.usd.get_context().open_stage(str(base)) is not False
 for _ in range(30):app.update()
 stage=omni.usd.get_context().get_stage()
 root=stage.GetPrimAtPath('/micromanipulator/root_joint')
 assert PhysxSchema.PhysxArticulationAPI(root).GetEnabledSelfCollisionsAttr().Get()
 world=World(stage_units_in_meters=1.,physics_dt=1/960,rendering_dt=1/30);world.reset()
 robot=Articulation(ARTICULATION_ROOT);robot.initialize();names=get_dof_names(robot);idx={n:i for i,n in enumerate(names)}
 home=np.array(DEFAULT_HOME_ACTION);apply_control_action(robot,idx,home);world.step(render=False)
 clearance=PlatformClearance.from_stage(stage)
 clearance.check(home,home)
 limits=np.array([JOINT_LIMITS[n] for n in CONTROL_ORDER])
 model_velocity=np.asarray(robot.get_joint_max_velocities()).ravel()
 for key,expected in zip(CONTROL_ORDER, JointMotion.velocity):
  for joint in GRIPPER_MAP.get(key,[key]):
   assert np.isclose(model_velocity[idx[joint]],expected,rtol=2e-5),(joint,model_velocity[idx[joint]],expected)
 def endpoint(label,start,goal):
  m=JointMotion(start,clearance)
  record=dict(label=label,start=start.tolist(),goal=goal.tolist())
  try:m.submit(goal)
  except ValueError as e:return dict(**record,status='blocked',reason=str(e))
  # Set an isolated fixture immediately before the requested endpoint; the last
  # segment is always driven through PhysX. No pose reset during that segment.
  near=goal+(start-goal)*.0008
  apply_control_action(robot,idx,near)
  m=JointMotion(near,clearance);m.submit(goal)
  for step in range(int(960*(m.duration+2.1))+1):
   measured=get_control_state(robot,names)
   reference=m.step(1/960,measured);drive_targets(robot,idx,reference);world.step(render=False)
   if m.status not in ('moving','settling'):break
  return dict(**record,status=m.status,error=(np.asarray(get_control_state(robot,names))-goal).tolist())
 def paths():
  for i,name in enumerate(CONTROL_ORDER):
   for j,s in enumerate(('min','max')):
    q=home.copy();q[i]=limits[i,j];yield name+'_'+s,home,q
  for j in range(2):yield f'dual_all_{j}',home,limits[:,j]
  for i in range(7):
   for j in range(2):
    for k in range(2):
     q=home.copy();q[[i,i+7]]=limits[[i,i+7],[j,k]];yield f'dual_{i}_{j}_{k}',home,q
  for y in (.005,.025,.045):
   for z in (0,.034,.075):
    q=home.copy();q[[0,7]]=.075;q[[1,8]]=y;q[[2,9]]=z;q[[6,13]]=0;yield f'converge_{y}_{z}',home,q
  # One continuous joint-space segment from minimum to maximum for each DOF.
  for i,name in enumerate(CONTROL_ORDER):
   lo=home.copy();hi=home.copy();lo[i],hi[i]=limits[i];yield 'stroke_'+name,lo,hi
  # One collision-free coordinated command spanning the complete jaw stroke.
  lo=home.copy();hi=home.copy();lo[[6,13]]=0;hi[[6,13]]=limits[[6,13],1];yield 'stroke_both_grippers',lo,hi
 results=[]
 for label,start,target in paths():
  r=endpoint(label,start,target);results.append(r)
  (out/'retest.json').write_text(json.dumps(results,indent=2))
  print('RANGE',label,r['status'],r.get('reason',''),flush=True)
 # Deliberately obstructed home-to-limit paths must be refused by the normal controller.
 assert any(r['status']=='blocked' and r['label']=='joint1_left_max' for r in results)
 expected_clear={'left_gripper_min','right_gripper_min','stroke_both_grippers','joint6_right_min'}
 assert {r['label'] for r in results if r['status']=='reached'} >= expected_clear
 assert all(r['status'] in ('reached','blocked') for r in results), [r for r in results if r['status']=='contact_or_tracking_error']
except BaseException:
 import traceback;traceback.print_exc();app._app.post_quit(1);raise
finally:app.close()
