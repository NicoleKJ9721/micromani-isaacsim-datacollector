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
 out=Path(os.environ.get('OUT','outputs/full_range_drives')).resolve();base=Path(os.environ.get('STAGE', ROOT/'outputs/assembly_physics/micromani_assembly.usda')).resolve()
 out.mkdir(parents=True,exist_ok=True)
 assert omni.usd.get_context().open_stage(str(base)) is not False
 for _ in range(30):app.update()
 stage=omni.usd.get_context().get_stage()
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
 # In this left-X fixture, Y=50 mm and Z=15 mm clear the operation table.
 x_fixture=home.copy()
 x_fixture[:3]=[0,.050,.015]
 groups=[]
 for axes,park in [([5,12,2,4,6,13],home),([9,1,8,7],home),([0],x_fixture),([11],home)]:
  lo=park.copy();hi=park.copy()
  for i in axes:lo[i],hi[i]=limits[i]
  groups.append(dict(indices=axes,start=lo.tolist(),goal=hi.tolist()))
 # Both RX axes traverse their complete travel. At Y=50 mm and raised Z,
 # move both X stages to 37.5 mm between the two end poses to clear the bases.
 lo=home.copy();lo[:6]=[0,.05,0,3.1416,.1396,-1.57];lo[7:13]=[0,.05,0,-3.1416,0,1.57]
 straight=lo.copy();straight[[3,10]]=0
 middle=lo.copy();middle[:6]=[.0375,.05,0,np.deg2rad(-120),0,0]
 middle[7:13]=[.0375,.05,0,np.deg2rad(105),0,0]
 end=middle.copy();end[[0,7]]=0;end[[3,10]]=[-3.1416,3.1416]
 for start,goal in zip((lo,straight,middle),(straight,middle,end)):
  groups.append(dict(indices=[3,10],start=start.tolist(),goal=goal.tolist()))
 world.set_simulation_dt(physics_dt=1/120,rendering_dt=1/30)
 results=[]
 for case in groups:
  start=np.array(case['start']);goal=np.array(case['goal']);dt=1/120
  if not results or not np.array_equal(results[-1]['goal'],start):
   apply_control_action(robot,idx,start)
   for i in range(36):
    drive_targets(robot,idx,start);world.step(render=False)
   m=JointMotion(start,clearance)
  m.submit(goal)
  last=np.array(get_control_state(robot,names));peak=np.zeros(14);initial=last.copy();trace=[initial]
  for step in range(int((m.duration+2.2)/dt)):
   before=np.array(get_control_state(robot,names))
   drive_targets(robot,idx,m.step(dt,before));world.step(render=False)
   state=np.array(get_control_state(robot,names))
   peak=np.maximum(peak,np.abs(state-before)/dt)
   if step%12==0 or m.status not in ('moving','settling'):
    clearance.check(last,state);last=state;trace.append(state)
   if m.status not in ('moving','settling'):break
  r=dict(**case,status=m.status,step=step+1,dt=dt,start_measured=initial.tolist(),end_measured=state.tolist(),peak_velocity=peak.tolist())
  np.save(out/('trace_'+str(len(results))+'.npy'),trace)
  results.append(r);(out/'swept_drives.json').write_text(json.dumps(results,indent=2))
  print('PHYSICAL',case['indices'],m.status,step+1,flush=True)
 assert all(r['status']=='reached' for r in results)
except BaseException:
 import traceback;traceback.print_exc();app._app.post_quit(1);raise
finally:app.close()
