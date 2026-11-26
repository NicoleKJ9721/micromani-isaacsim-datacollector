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
