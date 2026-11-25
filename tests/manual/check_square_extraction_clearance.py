"""Search exposed square-block rim contacts for T4, without moving the KZ station."""
from pathlib import Path
import json
import argparse
import sys
from collections import Counter

import numpy as np
from pxr import Usd, UsdGeom
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'isaacsim_tools'))
from micromani_lerobot_schema import STAGE_PATH, CONTROL_ORDER, JOINT_LIMITS
from micromani_clearance import PlatformClearance, stage_triangles
from micromani_robot_calibration import frames, tcp
from micromani_square_reach import pickup

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('out', type=Path)
parser.add_argument('--orientations', type=int, default=25000)
args = parser.parse_args()
out = args.out
stage = Usd.Stage.Open(STAGE_PATH)
base = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/micromanipulator/base_link'))).T
if not np.allclose(base, np.eye(4)):
    raise ValueError('The search expects the published identity base pose')
seat = np.array([.008,-.1,.197])
q0 = np.array(pickup(base,seat+[0,0,.0042],0,'left',False)['action'])
q0[6] = .00199
names = ['link'+str(i)+'_'+side for side in ('left','right') for i in range(1,7)]
names += ['link_finger'+str(i)+'_'+side for side in ('left','right') for i in (1,2)]
bodies = {}
for name in names:
    path = '/micromanipulator/'+name
    bodies[name] = stage_triangles(stage,path+'/visuals',path)
bodies['table'] = stage_triangles(stage,'/World/OperationTable')
qa = PlatformClearance(bodies)
qa.pairs = [(a,b) for a,b in qa.pairs if a=='table' or b=='table' or a.rsplit('_',1)[-1]!=b.rsplit('_',1)[-1]]
right_jac=np.column_stack([(tcp(q0+np.eye(14)[i]*1e-5,'right')[:3,3]-tcp(q0,'right')[:3,3])/1e-5 for i in (7,8,9)])
left_jac=np.column_stack([(tcp(q0+np.eye(14)[i]*1e-5,'left')[:3,3]-tcp(q0,'left')[:3,3])/1e-5 for i in (0,1,2)])
limits = np.array([JOINT_LIMITS[key] for key in CONTROL_ORDER[7:10]])
raised = np.linalg.solve(left_jac,[0,0,.0042])
counts = Counter()
clear = []
examples = {}
rng=np.random.default_rng(41000)
for trial in range(args.orientations):
    rx=rng.uniform(-85,-30)
    ry=rng.uniform(-58,35)
    yaw=rng.uniform(-7.9,7.9)
    jaw=rng.uniform(.004,.013)
    finger=int(rng.integers(1,3))
    q = q0.copy()
    q[10]=np.deg2rad(rx); q[11]=np.deg2rad(yaw); q[12]=np.deg2rad(ry); q[13]=jaw
    left_dx=float(rng.uniform(-.001,.001))
    left_tilt=float(rng.uniform(-1.5,1.5))
    q[5] += np.deg2rad(left_tilt)
    q[:3] += np.linalg.solve(left_jac,seat+[left_dx,0,.0042]-tcp(q,'left')[:3,3])
    finger_name='link_finger'+str(finger)+'_right'
    finger_pose=frames(q)[finger_name]
    points=bodies[finger_name] @ finger_pose[:3,:3].T + finger_pose[:3,3]
    tip=points[points[:,2] <= points[:,2].min()+1e-7].mean(axis=0)
    for dx,dy in ((2.55,0),(2.55,2.55),(2.55,-2.55),(0,-2.55),(0,2.55),(-2.55,0)):
        candidate=q.copy()
        target=seat+np.array([dx,dy,3.003])*.001
        candidate[7:10] += np.linalg.solve(right_jac,target-tip)
        if np.any(candidate[7:10] < limits[:,0]) or np.any(candidate[7:10]>limits[:,1]):
            counts['outside_travel']+=1
            continue
        end=candidate.copy()
        end[:3] += raised
        try:
            qa.check(candidate,end)
        except ValueError as exc:
            key=str(exc).split(' at path')[0]
            counts[key]+=1
            examples.setdefault(key,dict(left_dx=left_dx,left_tilt=left_tilt,rx=rx,ry=ry,yaw=yaw,dx=dx,dy=dy,finger=finger,jaw=jaw))
            continue
        counts['sampled_lift_clear']+=1
        clear.append(dict(left_dx=left_dx,left_tilt=left_tilt,rx=rx,ry=ry,yaw=yaw,dx=dx,dy=dy,finger=finger,jaw_m=jaw,
                          start=candidate.tolist(),raised=end.tolist()))
        if len(clear)>=16:
            break
    if trial and trial%1000==0:
        print('tested',trial,dict(counts),flush=True)
    if len(clear)>=16:
        break
out.write_text(json.dumps(dict(counts=counts,examples=examples,clear=clear,left_lift_mm=4.2,
                               nominal_rim_gap_um=3,first_clear_limit=16,seed=41000,orientation_count=trial+1),indent=2))
print(json.dumps(counts),flush=True)
