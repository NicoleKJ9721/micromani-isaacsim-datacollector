import copy
import json
import tempfile
import unittest
from pathlib import Path
import sys

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from report_square_batch import markdown, read_attempt, summarize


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

    def test_accepted_retry_coverage_pairs_plan_with_motion_for_the_same_seed(self):
        rows=[]
        for seed,planned,observed in [(30001,True,0),(30002,False,1),(30003,True,2),(30004,True,None)]:
            item=dict(trial(str(seed),seed=seed,passed=True),accepted=True)
            item['scheduled']['pickup_retries']=planned
            item['observed']={} if observed is None else {'pickup_retries':observed}
            rows.append(item)
        pilot=trial('pilot',seed=30001,passed=True)
        pilot['observed']={'pickup_retries':1}
        report=summarize([*rows,pilot])
        result=report['accepted_event_coverage']['pickup_retries']
        self.assertEqual(result,dict(planned=[30001,30003,30004],confirmed=[30003],
                                     planned_without_event=[30001],unplanned_observed=[30002],
                                     missing_observation=[30004]))
        self.assertIn('| 重新夹取 | 1/3 | 1 | 1 |',markdown(report))
        del report['accepted_event_coverage']
        self.assertIn('正式计数 4 条',markdown(report))


    def test_repeated_contact_failure_has_one_cause_even_at_different_steps(self):
        a=trial('a')
        b=copy.deepcopy(a)
        b.update(trial='b',reasons=['square stock intersects finger meshes at physics step 818',
                                    'square stock intersects finger meshes at physics step 825'])
        out=summarize([a,b])
        self.assertEqual(out['failure_causes'],{'finger_peg_mesh_intersection':2})
        self.assertEqual(out['accepted'],0)
        self.assertEqual(out['error_ranges']['action_latency_frames'],{'min':2,'max':2,'samples':2})

    def test_tray_collisions_at_different_steps_trigger_batch_review(self):
        rows = [dict(trial(str(i), seed=30000+i, passed=i<21), formal=True, accepted=i<21)
                for i in range(25)]
        reasons = ['square peg intersects tray at physics step 3510',
                   'square peg intersects tray at physics step 4798',
                   'square holder intersects finger meshes at physics step 3510',
                   'square peg intersects finger meshes at physics step 3510']
        for row, reason in zip(rows[-4:], reasons):
            row['reasons'] = [reason]
        report = summarize(rows)
        self.assertEqual(report['batch_quality']['stop_reasons'], ['dominant_failure'])
        self.assertEqual(report['failure_causes'], {'peg_tray_mesh_intersection':2,
                         'finger_holder_mesh_intersection':1, 'finger_peg_mesh_intersection':1})
        self.assertEqual(report['trials'][-4]['reasons'], [reasons[0]])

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

    def test_startup_collision_counts_as_an_attempt_without_a_recorded_episode(self):
        with tempfile.TemporaryDirectory() as tmp:
            trial_dir=Path(tmp)/'trial'
            trial_dir.mkdir()
            plan=dict(task='T3',batch=1,seed=30002,pocket='F3-1',tier=3,
                      retry_pick=False,retry_insert=False,correction_demo=False)
            init=dict(valid=False,checked_steps=32,reason='square peg intersects tray at physics step 4',
                      schedule=plan,formal=True)
            (trial_dir/'physics_initialization.json').write_text(json.dumps(init))
            engine=trial_dir.parent/'engine.physics.json'
            engine.write_text(json.dumps(dict(physics_log_clean=True,child_exit_code=1)))
            failed=read_attempt(trial_dir)
            out=summarize([failed])
            self.assertEqual((out['attempts'],out['accepted'],out['frames'],out['initialization_failures']),(1,0,0,1))
            self.assertIsNone(out['mean_duration_s'])
            self.assertEqual(out['batch_quality']['failure_causes'],{'peg_tray_mesh_intersection':1})
            self.assertIn('复位阶段失败 1 次',markdown(out))
            mixed=summarize([failed,trial('recorded',passed=True)])
            self.assertEqual(mixed['mean_duration_s'],2.1)
            self.assertEqual(mixed['frames'],63)
            engine.write_text(json.dumps(dict(physics_log_clean=False,child_exit_code=2)))
            with self.assertRaisesRegex(ValueError,'invalid physics'):
                read_attempt(trial_dir)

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

    def test_quality_review_uses_completed_formal_batch_and_preserves_denominators(self):
        rows=[]
        for i in range(25):
            item=dict(trial(str(i),seed=30000+i,passed=i<20),formal=True,contact_untrusted=i<2,accepted=i<20)
            item['reasons']=[] if item['passed'] else ['cause_'+str(i)]
            rows.append(item)
        pilot=dict(trial('pilot',seed=30000),formal=False,contact_untrusted=True)
        pending=summarize(rows[:24]+[pilot])['batch_quality']
        self.assertEqual(pending['status'],'incomplete')
        result=summarize(rows+[pilot])['batch_quality']
        self.assertEqual(result['status'],'ready_for_visual_review')
        self.assertEqual((result['successful'],result['attempts'],result['contact_untrusted']),(20,25,2))
        rows[19].update(passed=False,accepted=False,reasons=['cause_20'])
        for row in rows[21:23]:row['reasons']=['cause_20']
        rows[2]['contact_untrusted']=True
        result=summarize(rows+[pilot])['batch_quality']
        self.assertEqual(result['status'],'stop_for_review')
        self.assertEqual(set(result['stop_reasons']),{'success_rate','dominant_failure','contact_untrusted'})
        self.assertEqual(result['failure_causes']['cause_20'],4)

    def test_dominant_failure_at_exactly_half_and_untrusted_at_exactly_ten_percent(self):
        rows=[]
        for i in range(30):
            item=dict(trial(str(i),seed=30000+i%25,passed=i<24),formal=True,accepted=i<24,
                      contact_untrusted=i<3)
            item['reasons']=[] if item['passed'] else [('slip' if i<27 else str(i))]
            rows.append(item)
        result=summarize(rows)['batch_quality']
        self.assertEqual((result['scheduled_seeds'],result['attempts']),(25,30))
        self.assertEqual(result['stop_reasons'],['dominant_failure'])
