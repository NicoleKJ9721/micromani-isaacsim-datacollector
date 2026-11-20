"""Nominal tool kinematics for a vertical approach to observed tabletop targets."""
import math
import numpy as np
from micromani_robot_calibration import tcp
from micromani_lerobot_schema import DEFAULT_HOME_ACTION
def downward_options(q,side,point):
    base=0 if side=='left' else 7
    H=tcp(DEFAULT_HOME_ACTION,side)
    local_axis=H[:3,:3].T@np.array([1. if side=='left' else -1.,0,0])
    for roll in (0.,math.pi,-math.pi):
        for pitch in (-math.pi/2,math.pi/2):
            for yaw in np.deg2rad([0,-4,4,-8,8]):
                t=q.copy();t[base+3:base+6]=[roll,yaw,pitch]
                mat=tcp(t,side);ax=mat[:3,:3]@local_axis
                if ax[2]>-.999:continue
                J=[]
                for j in range(base,base+3):
                    tmp=t.copy();tmp[j]+=.0001;J.append((tcp(tmp,side)[:3,3]-mat[:3,3])/.0001)
                t[base:base+3]+=np.linalg.solve(np.array(J).T,np.array(point)-mat[:3,3])
                if np.all(t[base:base+3]>0) and np.all(t[base:base+3]<[.075,.050,.075]):yield t
