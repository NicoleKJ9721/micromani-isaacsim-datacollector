import numpy as np
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_events import observed_events


def row(i,phase,kind=None,**details):
    return dict(frame_index=i,sim_time_s=i/30,phase=phase,
                operator_event=None if kind is None else dict(kind=kind,**details))


class ObservedEventsTests(unittest.TestCase):
    def test_style_motion_measures_delayed_return_and_moving_pause(self):
        from micromani_square_events import operator_motion_witnesses
        tags=[('align','pause',None)]*6+[('lift','lateral_adjustment',-40.)]*5+[('lift',None,None)]*3
        y_um=[0,3,4,4,6,8,8,8,8,-12,-29,-8,7,7]
        points=np.zeros((len(tags),3));points[:,1]=np.array(y_um)*1e-6
        pause,wiggle=operator_motion_witnesses(tags,points,1)
        self.assertAlmostEqual(pause['peak_tcp_excursion_um'],4.)
        self.assertAlmostEqual(wiggle['outbound_dy_um'],-37.)
        self.assertAlmostEqual(wiggle['return_dy_um'],36.)
        self.assertEqual(wiggle['peak_frame'],10)
        self.assertAlmostEqual(wiggle['residual_dy_um'],-1.)

    def test_truncated_adjustment_and_motionless_labels_have_no_false_return(self):
        from micromani_square_events import operator_motion_witnesses
        tags=[('lift','lateral_adjustment',40.)]*6
        self.assertEqual(operator_motion_witnesses(tags,np.zeros((6,3)),2)[0]['complete_window'],False)
        tags.extend([('lift',None,None)]*3)
        event,=operator_motion_witnesses(tags,np.zeros((9,3)),2)
        self.assertEqual((event['outbound_dy_um'],event['return_dy_um']),(0.,0.))


    def test_offset_and_preventive_withdrawal_do_not_count_as_contact_retry(self):
        frames=[row(0,'pick_approach','initial_pick_offset'),row(1,'close'),row(2,'lift'),
                row(3,'probe','planned_entry_offset'),row(4,'probe','withdraw_and_recenter'),row(5,'insert')]
        q={'insertion_attempts':[{'kind':'precontact_correction','predicted_wall_gap_mm':-.01,
                                  'measured_wrist_change_N':.001}]}
        events=observed_events(frames,q)
        self.assertEqual(events['pickup_retries'],0)
        self.assertEqual(events['insertion_retries'],0)
        self.assertEqual(events['force_triggered_corrections'],0)
        self.assertEqual(events['preventive_corrections'],0)

    def test_preventive_correction_requires_measured_withdrawal_and_realignment(self):
        def at(i,phase,kind,x_mm,height_mm):
            frame=row(i,phase,kind)
            peg=np.eye(4);peg[:3,3]=[x_mm*.001,0.,height_mm*.001]
            return dict(frame,peg_pose_m=peg.tolist(),block_pose_m=np.eye(4).tolist(),width_mm=3.98)
        begin=at(0,'probe','withdraw_and_recenter',.026,3.006)
        raised=at(1,'probe','withdraw_and_recenter',.026,3.106)
        aligned=at(2,'align',None,0.,3.2)
        next_insert=at(3,'insert',None,0.,3.2)
        self.assertEqual(observed_events([begin,raised],{})['preventive_corrections'],0)
        self.assertEqual(observed_events([begin,aligned,next_insert],{})['preventive_corrections'],1)
        jammed=at(2,'align',None,.026,3.2)
        self.assertEqual(observed_events([begin,raised,jammed],{})['preventive_corrections'],0)
        self.assertEqual(observed_events([begin,at(2,'align',None,0.,3.006)],{})['preventive_corrections'],0)

    def test_repeated_close_requires_measured_reopening_and_closing(self):
        phases=['close','pick_retry','pick_approach','close','close','close']
        def run(gaps):
            frames=[dict(row(i,p),reported_jaw_gap_mm=g,measured_jaw_gap_mm=g) for i,(p,g) in enumerate(zip(phases,gaps))]
            return observed_events(frames,{})
        self.assertEqual(run([4.9,4.9,6.2,6.2])['pickup_retries'],0)
        self.assertEqual(run([4.9,4.9,4.9,4.9,4.8])['pickup_retries'],0)
        result=run([4.9,4.9,6.2,6.2,6.0,5.8])
        self.assertEqual(result['pickup_retries'],1)
        self.assertEqual(result['witnesses'][0]['frame'],4)

    def test_retry_uses_a_frame_with_both_reported_and_measured_reopening(self):
        phases = ['close','pick_retry','pick_approach','close','close']
        def run(gaps):
            frames = [dict(row(i,p),reported_jaw_gap_mm=a,measured_jaw_gap_mm=b)
                      for i,(p,(a,b)) in enumerate(zip(phases,gaps))]
            return observed_events(frames,{})
        gaps = [(5.,5.),(5.2,4.9),(5.1,5.15),(5.1,5.15),(4.95,4.98)]
        result = run(gaps)
        self.assertEqual(result['pickup_retries'],1)
        self.assertEqual(result['witnesses'][0]['reopened_mm'],5.15)
        gaps[2] = (4.95,5.15)
        self.assertEqual(run(gaps)['pickup_retries'],0)

    def test_requires_reentry_after_a_measured_interruption(self):
        frames=[row(0,'close'),row(1,'pick_retry','retry_pick'),row(2,'pick_approach'),
                row(3,'close'),row(4,'insert'),row(5,'withdraw','insertion_retry',reason='stalled',attempt=2),
                row(6,'align'),row(7,'insert')]
        quality={'insertion_attempts':[{'kind':'interrupted_stroke','attempt':1,'reason':'stalled',
                                        'height_mm':1.2,'force_N':.02}]}
        events=observed_events(frames,quality)
        self.assertEqual(events['pickup_retries'],0)
        self.assertEqual(events['insertion_retries'],1)
        self.assertEqual(events['force_triggered_corrections'],0)
        self.assertEqual(observed_events(frames[:-1],quality)['insertion_retries'],0)
        self.assertEqual(observed_events(frames,{})['insertion_retries'],0)

    def test_force_trigger_and_transient_events_are_counted_once(self):
        frames=[row(0,'insert'),row(1,'withdraw','insertion_retry',reason='force_limit',attempt=2),
                row(2,'withdraw','insertion_retry',reason='force_limit',attempt=2),row(3,'align'),row(4,'insert'),
                row(5,'align','pause'),row(6,'align','pause'),row(7,'align'),row(8,'align','pause')]
        q={'insertion_attempts':[{'kind':'interrupted_stroke','attempt':1,'reason':'force_limit',
                                 'height_mm':.4,'force_N':.53}]}
        events=observed_events(frames,q)
        self.assertEqual(events['insertion_retries'],1)
        self.assertEqual(events['force_triggered_corrections'],1)
        self.assertEqual(events['pauses'],2)

    def test_measured_probe_needs_a_withdrawal_realignment_and_reentry_to_count(self):
        def at(i,phase,kind,x,z):
            peg=np.eye(4);peg[:3,3]=[x*.001,0.,z*.001]
            return dict(row(i,phase,kind),peg_pose_m=peg.tolist(),block_pose_m=np.eye(4).tolist(),width_mm=3.98)
        frames=[at(0,'probe','withdraw_and_recenter',.026,3.006),
                at(1,'align',None,0.,3.2),at(2,'insert',None,0.,3.19)]
        record=dict(kind='probe_contact',reason='contact_rise',force_N=.063,height_mm=3.006,sim_time_s=0.)
        result=observed_events(frames,{'insertion_attempts':[record]})
        self.assertEqual(result['force_triggered_corrections'],1)
        self.assertEqual(result['insertion_retries'],1)
        self.assertEqual(result['preventive_corrections'],0)
        self.assertEqual(result['witnesses'][-1]['prior_stop'],record)
        self.assertEqual(observed_events(frames[:2],{'insertion_attempts':[record]})['insertion_retries'],0)
        self.assertEqual(observed_events(frames,{})['insertion_retries'],0)
