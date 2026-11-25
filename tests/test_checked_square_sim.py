import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from run_checked_square_sim import run


class CheckedSquareSimTests(unittest.TestCase):
    def test_cooker_warning_stops_the_child_before_more_images_are_saved(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d);log=root/'run.log';marker=root/'later'
            cmd=[sys.executable,'-u','-c',
                 "import sys,time,pathlib;print('[Warning] [omni.physx.cooking.plugin] UjitsoMeshCookingContext: cooking failure for /World/Finger',flush=True);time.sleep(.5);pathlib.Path(sys.argv[1]).touch()",str(marker)]
            self.assertNotEqual(run(log,cmd),0)
            self.assertFalse(marker.exists())
            proof=json.loads(log.with_suffix('.physics.json').read_text())
            self.assertFalse(proof['physics_log_clean'])
            self.assertIn('/World/Finger',proof['first_physics_error'])

    def test_valid_physics_log_preserves_an_unsuccessful_episode_exit(self):
        with tempfile.TemporaryDirectory() as d:
            log=Path(d)/'run.log'
            self.assertEqual(run(log,[sys.executable,'-c',"print('SQUARE_TRIAL_FAILED slip');raise SystemExit(1)"]),1)
            self.assertTrue(json.loads(log.with_suffix('.physics.json').read_text())['physics_log_clean'])
