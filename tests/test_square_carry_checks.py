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

    def test_successful_grasp_is_tracked_from_lift_and_restarts_after_a_pick_retry(self):
        identity = np.eye(4)
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            for phases, shifts, second_shifts, expected in [
                    (['lift','lift','carry'],[0.,.12,.12],[0.,0.,0.],.12),
                    (['lift','lift','carry'],[0.,0.,0.],[0.,.13,0.],.13),
                    (['lift','lift','pick_retry','close','lift','carry'],[0.,.12,.2,.3,.3,.31],[0.]*6,.01)]:
                public, expert = [], []
                for i,(phase,shift_mm) in enumerate(zip(phases,shifts)):
                    peg = identity.copy()
                    peg[0,3] = shift_mm*.001
                    second = identity.copy()
                    second[0,3] = second_shifts[i]*.001
                    public.append(dict(frame_index=i,timestamp=i/30,simulation_time=i/30,
                                       measured_state=list(DEFAULT_HOME_ACTION),observation_force_torque=[0.]*12))
                    expert.append(dict(frame_index=i,sim_time_s=i/30,phase=phase,width_mm=3.98,
                                       peg_pose_m=peg.tolist(),finger_pose_m=identity.tolist(),
                                       block_pose_m=identity.tolist(),second_finger_pose_m=second.tolist(),grasp=dict(passed=True)))
                for name,rows in [('frames',public),('expert',expert)]:
                    (folder/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
                result=audit(folder,load_config())
                self.assertAlmostEqual(result['slip_mm'],expected)
                self.assertEqual(result['checks']['grip_slip'],expected<.1)

    def test_transient_short_exposure_and_missing_evidence_stay_visible_after_recovery(self):
        good=dict(bilateral=True,axis_error_deg=.1,exposed_mm=4.0,passed=True)
        short=dict(good,exposed_mm=3.15,passed=False)
        # Both contacts are high enough, but the second finger extends into the 3 mm insertion stroke.
        obstructed=dict(good,free_pin_lengths_mm=[3.5,2.9])
        insufficient_margin=dict(good,free_pin_lengths_mm=[3.05,3.5])
        clear=dict(good,free_pin_lengths_mm=[3.1,3.5])
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            for samples,expected_bad,expected_missing in (
                    ([good,good,good],[],0),([good,short,good],[1],0),([good,None,good],[],1),
                    ([clear,obstructed,clear],[1],0),([clear,insufficient_margin,clear],[1],0),
                    ([clear,clear,clear],[],0)):
                public=[];expert=[]
                for i,grasp in enumerate(samples):
                    public.append(dict(frame_index=i,timestamp=i/30,simulation_time=i/30,
                                       measured_state=list(DEFAULT_HOME_ACTION),observation_force_torque=[0.]*12))
                    row=dict(frame_index=i,sim_time_s=i/30,phase='carry',width_mm=3.98,
                             peg_pose_m=np.eye(4).tolist(),block_pose_m=np.eye(4).tolist(),
                             finger_pose_m=np.eye(4).tolist())
                    if grasp is not None:
                        row['grasp']=grasp
                    expert.append(row)
                for name,rows in [('frames',public),('expert',expert)]:
                    (folder/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
                report=audit(folder,load_config())
                self.assertEqual(report['checks']['held_grasp'],not (expected_bad or expected_missing))
                self.assertEqual(report['held_grasp']['first_failed_frame'],next(iter(expected_bad),None))
                self.assertEqual(report['held_grasp']['missing_frames'],expected_missing)
                self.assertEqual(report['held_grasp']['frames'],len(samples))

    def test_microscope_checks_precontact_retries_and_seated_parts(self):
        cfg=load_config()
        phases=['align','probe','align','insert','release']
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp)
            for outside in (None,0,1,4):
                with self.subTest(outside=outside):
                    public=[];expert=[]
                    for i,phase in enumerate(phases):
                        part=np.eye(4);part[:3,3]=cfg['target_world_m']
                        block=part.copy()
                        if i==outside:
                            block[0,3]+=.1
                        public.append(dict(frame_index=i,timestamp=i/30,simulation_time=i/30,
                                           measured_state=list(DEFAULT_HOME_ACTION),observation_force_torque=[0.]*12))
                        expert.append(dict(frame_index=i,sim_time_s=i/30,phase=phase,width_mm=3.98,
                                           peg_pose_m=part.tolist(),block_pose_m=block.tolist(),
                                           finger_pose_m=part.tolist(),tcp_pose_m=part.tolist()))
                    for name,rows in [('frames',public),('expert',expert)]:
                        (folder/(name+'.jsonl')).write_text(''.join(json.dumps(r)+'\n' for r in rows))
                    report=audit(folder,cfg)
                    self.assertEqual(report['checks']['microscope_framing'],outside is None)
