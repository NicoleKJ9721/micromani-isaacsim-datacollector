import copy
import json
import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from report_square_batch import read_attempt, summarize


def trial(name,seed=30001,passed=False):
    return dict(trial=name,seed=seed,batch=1,level=2,pocket='F2-3',duration_s=2.1,frames=63,
                accepted=False,passed=passed,errors={'action_latency_frames':2},lights={},
                scheduled={'pickup_retries':True,'insertion_retries':False,'force_triggered_corrections':False},
                observed=None,reasons=[] if passed else ['square peg intersects finger meshes at physics step 123'])


class TestSquareBatchReport(unittest.TestCase):
    def test_counts_attempts_and_only_explicitly_accepted_unique_successes(self):
        fail=trial('original')
        commissioning=trial('commissioning',passed=True)
        accepted=dict(trial('formal',passed=True),accepted=True)
        accepted['observed']={'pickup_retries':1,'insertion_retries':0,'force_triggered_corrections':0}
        out=summarize([fail,commissioning,accepted])
        self.assertEqual((out['attempts'],out['passed_trials'],out['unique_seeds'],out['accepted']),(3,2,1,1))
        self.assertEqual(out['observed']['pickup_retries'],{'episodes':1,'with_event':1})
        self.assertEqual(out['scheduled']['pickup_retries'],3)
        self.assertEqual(out['tiers_accepted'],{2:1})
        with self.assertRaisesRegex(ValueError,'accepted seed'):
            summarize([accepted,dict(accepted,trial='duplicate-success')])

    def test_repeated_contact_failure_has_one_cause_even_at_different_steps(self):
        a=trial('a')
        b=copy.deepcopy(a)
        b.update(trial='b',reasons=['square stock intersects finger meshes at physics step 818',
                                    'square stock intersects finger meshes at physics step 825'])
        out=summarize([a,b])
        self.assertEqual(out['failure_causes'],{'finger_peg_mesh_intersection':2})
        self.assertEqual(out['accepted'],0)
        self.assertEqual(out['error_ranges']['action_latency_frames'],{'min':2,'max':2,'samples':2})

    def test_grip_drift_uses_stage_for_failure_family_and_keeps_observations(self):
        item=trial('held')
        item['reasons']=['square grip changed during carry: 0.106886 mm, 0.531709 deg']
        out=summarize([item])
        self.assertEqual(out['failure_causes'],{'grip_drift_during_carry':1})
        self.assertEqual(out['trials'][0]['reasons'],item['reasons'])

    def test_reject_duplicate_input_and_cross_batch_pooling(self):
        a=trial('a')
        with self.assertRaisesRegex(ValueError,'duplicate trial'):
            summarize([a,a])
        with self.assertRaisesRegex(ValueError,'one batch'):
            summarize([a,dict(a,trial='b',batch=2)])

    def test_native_validity_marker_and_engine_report_override_quality(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'trial'
            (root/'raw').mkdir(parents=True)
            row=dict(task='T3',seed=30001,tier=2,pocket='F2-3',batch=1,
                     retry_pick=False,retry_insert=False,correction_demo=False)
            quality=dict(passed=False,fail_reasons=['touch'],counted_as_accepted_demonstration=False)
            episode=dict(status='saved',frames=63,quality=quality,outcome='failure',errorInjection={},
                         randomization=dict(schedule=row,seed=30001,level=2,lights={}))
            (root/'raw/session.json').write_text(json.dumps(dict(fps=30,episodes=[episode])))
            (root/'quality.json').write_text(json.dumps(quality))
            marker=root/'physics_initialization.json'
            marker.write_text(json.dumps({'valid':True}))
            self.assertEqual(read_attempt(root)['duration_s'],2.1)
            marker.write_text(json.dumps({'valid':False}))
            with self.assertRaisesRegex(ValueError,'invalid physics'):
                read_attempt(root)
            marker.unlink()
            (root.parent/'engine.physics.json').write_text(json.dumps(dict(physics_log_clean=False,child_exit_code=2)))
            with self.assertRaisesRegex(ValueError,'invalid physics'):
                read_attempt(root)
            engine=root.parent/'engine.physics.json'
            engine.write_text(json.dumps(dict(physics_log_clean=True,child_exit_code=1)))
            physical_failure=read_attempt(root)
            self.assertEqual(physical_failure['reasons'],['touch'])
            self.assertFalse(physical_failure['accepted'])
            (root/'error.log').write_text('Traceback: interrupted during export')
            with self.assertRaisesRegex(ValueError,'invalid physics'):
                read_attempt(root)
            (root/'error.log').unlink()
            engine.write_text(json.dumps(dict(physics_log_clean=True,child_exit_code=-15)))
            with self.assertRaisesRegex(ValueError,'invalid physics'):
                read_attempt(root)
            engine.unlink()
            quality.update(passed=True,fail_reasons=[],counted_as_accepted_demonstration=True)
            episode['outcome']='success'
            (root/'raw/session.json').write_text(json.dumps(dict(fps=30,episodes=[episode])))
            (root/'quality.json').write_text(json.dumps(quality))
            with self.assertRaisesRegex(ValueError,'missing physics engine result'):
                read_attempt(root)
            engine.write_text(json.dumps(dict(physics_log_clean=True,child_exit_code=0)))
            self.assertTrue(read_attempt(root)['accepted'])
