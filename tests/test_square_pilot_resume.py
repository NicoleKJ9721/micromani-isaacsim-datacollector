import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from record_square_pilots import collect, select_rows

ROWS=[dict(task='T3',tier=i+1,pocket=f'F{i+1}-1',seed=30000+i) for i in range(3)]


class SquarePilotResumeTests(unittest.TestCase):
    def test_resume_reuses_saved_pilot_and_repeats_only_interrupted_seed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'pilots'
            calls=[]
            def launch(row,folder,lock):
                calls.append(row['seed'])
                if calls==[30000,30001]:
                    (folder/'engine.log').write_text('interrupted')
                    return 2
                ep=dict(status='saved',frames=10,randomization={'schedule':row},
                        quality=dict(passed=True),outcome='unlabeled')
                (folder/'trial/raw').mkdir(parents=True)
                (folder/'trial/raw/session.json').write_text(json.dumps({'episodes':[ep]}))
                (folder/'trial/quality.json').write_text(json.dumps(ep['quality']))
                (folder/'engine.physics.json').write_text(json.dumps({'physics_log_clean':True,'child_exit_code':0}))
                return 0
            self.assertFalse(collect(root,ROWS,False,launch))
            self.assertTrue(collect(root,ROWS,True,launch))
            self.assertTrue(collect(root,ROWS,True,launch))
            self.assertEqual(calls,[30000,30001,30001,30002])
            self.assertEqual(len(list((root/'30001').glob('attempt_*'))),2)

    def test_failed_physics_cannot_be_reused_as_a_pass(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'pilots'
            def invalid(row,folder,lock):
                (folder/'trial').mkdir()
                (folder/'engine.physics.json').write_text(json.dumps({'physics_log_clean':False,'child_exit_code':0}))
                (folder/'trial/quality.json').write_text(json.dumps({'passed':True}))
                return 0
            self.assertFalse(collect(root,ROWS[:1],False,invalid))
            self.assertFalse(collect(root,ROWS[:1],True,invalid))
            self.assertEqual(len(list((root/'30000').glob('attempt_*'))),2)

    def test_explicit_failed_initialization_is_not_reused_by_resume(self):
        from record_square_pilots import passed
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)
            d=root/'trial'
            (d/'raw').mkdir(parents=True)
            quality=dict(passed=True,counted_as_accepted_demonstration=True)
            ep=dict(status='saved',frames=10,randomization={'schedule':ROWS[0]},quality=quality,outcome='success')
            (d/'raw/session.json').write_text(json.dumps({'episodes':[ep]}))
            (d/'quality.json').write_text(json.dumps(quality))
            (root/'engine.physics.json').write_text(json.dumps(dict(physics_log_clean=True,child_exit_code=0)))
            self.assertTrue(passed(root,ROWS[0],formal=True))
            marker=d/'physics_initialization.json'
            marker.write_text(json.dumps(dict(valid=False,checked_steps=32)))
            self.assertFalse(passed(root,ROWS[0],formal=True))
            marker.write_text(json.dumps(dict(valid=True,checked_steps=960)))
            self.assertTrue(passed(root,ROWS[0],formal=True))

    def test_active_writer_owns_the_session(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'pilots'
            def other_writer(row,folder,lock):
                with self.assertRaises(BlockingIOError):
                    collect(root,ROWS,True,other_writer)
                return 1
            self.assertFalse(collect(root,ROWS,False,other_writer))
            self.assertEqual(len(list(root.glob('*/attempt_*'))),1)

    def test_filter_by_level_before_limiting_count_and_reject_missing_rows(self):
        rows=[dict(ROWS[0],task='T4')]+ROWS
        self.assertEqual(select_rows(rows,30000,1,2),ROWS[1:2])
        with self.assertRaises(ValueError):
            select_rows(rows,30002,2,None)

    def test_formal_order_samples_pockets_and_tiers_without_changing_seed_assignments(self):
        schedule=Path(__file__).resolve().parents[1]/'config/square_collection_schedule.json'
        rows=json.loads(schedule.read_text())['rows']
        planned=select_rows(rows,30000,200,None)
        actual=select_rows(rows,30000,200,None,formal=True)
        self.assertEqual(sorted(actual,key=lambda row:row['seed']),planned)
        self.assertEqual([row['batch'] for row in actual],[row['batch'] for row in planned])
        for batch in {row['batch'] for row in planned}:
            tiers=lambda group:[row['tier'] for row in group if row['batch']==batch]
            self.assertNotEqual(tiers(actual),tiers(planned))
        self.assertEqual(select_rows(list(reversed(rows)),30000,200,None,formal=True),actual)
        self.assertEqual(select_rows(rows,30003,1,1,formal=True),[planned[3]])

    def test_a_passing_commissioning_run_is_rerecorded_for_formal_collection(self):
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'batch'
            def launch(row,folder,lock):
                formal=folder.name=='attempt_0001'
                quality=dict(passed=True,counted_as_accepted_demonstration=formal)
                episode=dict(status='saved',outcome='success' if formal else 'unlabeled',frames=4,
                             randomization={'schedule':row},quality=quality)
                (folder/'trial/raw').mkdir(parents=True)
                (folder/'trial/raw/session.json').write_text(json.dumps({'episodes':[episode]}))
                (folder/'trial/quality.json').write_text(json.dumps(quality))
                (folder/'engine.physics.json').write_text(json.dumps({'physics_log_clean':True,'child_exit_code':0}))
                return 0
            self.assertTrue(collect(root,ROWS[:1],False,launch))
            self.assertTrue(collect(root,ROWS[:1],True,launch,formal=True))
            self.assertTrue(collect(root,ROWS[:1],True,launch,formal=True))
            self.assertEqual(len(list((root/'30000').glob('attempt_*'))),2)
