import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_lerobot_schema import DEFAULT_HOME_ACTION
from micromani_microscope import load_config
from micromani_square_trajectory import audit


class CarryChecks(unittest.TestCase):
    def test_measured_rigid_tcp_motion_is_used_when_joint_fk_is_stationary(self):
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            frames=[]
            truth=[]
            for i in range(2):
                tcp_pose=np.eye(4)
                tcp_pose[1,3]=i*.0002
                frames.append(dict(frame_index=i,timestamp=i/30,simulation_time=i/30,
                                   measured_state=list(DEFAULT_HOME_ACTION),observation_force_torque=[0.]*12))
                truth.append(dict(frame_index=i,sim_time_s=i/30,phase='carry',width_mm=3.98,
                                  peg_pose_m=np.eye(4).tolist(),finger_pose_m=np.eye(4).tolist(),
                                  block_pose_m=np.eye(4).tolist(),tcp_pose_m=tcp_pose.tolist()))
            for name,rows in [('frames',frames),('expert',truth)]:
                (folder/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
            report=audit(folder,load_config())
            self.assertAlmostEqual(report['speed_by_phase_mm_s']['carry'],6.0)
            self.assertFalse(report['checks']['translation_speed'])

    def test_slip_during_transfer_that_recovers_before_alignment_is_reported(self):
        phases=['carry','carry','carry','align']
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            public=[];expert=[]
            for i,phase in enumerate(phases):
                pose=np.eye(4)
                if i==1:
                    pose[1,3]=.00012
                public.append({'frame_index':i,'timestamp':i/30,'simulation_time':i/30,
                               'measured_state':list(DEFAULT_HOME_ACTION),'observation_force_torque':[0.]*12})
                expert.append({'frame_index':i,'sim_time_s':i/30,'phase':phase,'width_mm':3.98,
                               'peg_pose_m':pose.tolist(),'block_pose_m':np.eye(4).tolist(),
                               'finger_pose_m':np.eye(4).tolist()})
            for name,rows in [('frames',public),('expert',expert)]:
                (folder/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
            report=audit(folder,load_config())
            self.assertAlmostEqual(report['slip_mm'],.12)
            self.assertFalse(report['checks']['grip_slip'])
