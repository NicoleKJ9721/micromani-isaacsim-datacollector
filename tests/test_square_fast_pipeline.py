import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'scripts'), str(ROOT/'isaacsim_tools')]


class FastPipelineTests(unittest.TestCase):
    def test_follow_drains_final_row_and_rejects_partial_tail(self):
        from micromani_export_session import follow_square_rows
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            path = folder/'frames.jsonl'
            path.write_text('')
            row = {'frame_index': 0, 'images': {'global': 'images/global/000000.png'}}
            def finish():
                path.write_text(json.dumps(row) + '\n')
                return 0
            saved = []
            self.assertEqual(list(follow_square_rows(folder, saved, finish, {'global'})), [row])
            self.assertEqual(saved, [row])
            path.write_text('{"frame_index":')
            with self.assertRaisesRegex(ValueError, 'partial'):
                list(follow_square_rows(folder, [], lambda: 0, {'global'}))

    def test_follow_rejects_failed_producer_and_escaped_frame(self):
        from micromani_export_session import follow_square_rows
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            path = folder/'frames.jsonl'
            path.write_text('')
            with self.assertRaisesRegex(RuntimeError, 'producer'):
                list(follow_square_rows(folder, [], lambda: 2, {'global'}))
            path.write_text(json.dumps({'frame_index': 0, 'images': {'global': '../outside.png'}})+'\n')
            with self.assertRaisesRegex(ValueError, 'path'):
                list(follow_square_rows(folder, [], lambda: 0, {'global'}))

    def test_fast_clock_requires_calibration_and_split_fingers(self):
        from micromani_record_square_trial import validate_fast_clock
        for fit, hz, split in [(None,480,True),({'hz':960},480,True),({'hz':1920},960,True),({'hz':1920},480,False)]:
            with self.assertRaises(ValueError):
                validate_fast_clock(fit,hz,split)
        validate_fast_clock({'hz':1920},480,True)

    def test_preflight_and_accepted_seed_do_not_start_or_create_a_run(self):
        from collect_square_480 import main
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            index = root/'accepted.json'
            index.write_text(json.dumps({'30000': {'counted': True, 'kind': 'formal_collection'}}))
            for seed,mode in [('30021','--check'),('30000','--record')]:
                command = ['collect',mode,'--formal','--seed',seed,'--accepted-index',str(index),
                           '--session',str(root/'runs')]
                with patch.object(sys,'argv',command), patch('collect_square_480.workstation'), \
                        patch('collect_square_480.collect') as capture:
                    main()
                    capture.assert_not_called()
                    self.assertFalse((root/'runs').exists())

    def test_partial_or_commissioning_attempt_does_not_skip_formal_seed(self):
        from collect_square_480 import accepted
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            pending = root/'formal/30021/attempt_1'
            pending.mkdir(parents=True)
            (pending/'quality.json').write_text('{"passed":true}')
            index = root/'missing.json'
            self.assertFalse(accepted(30021,root,index))
            (pending/'completed.json').write_text('{"formal":false}')
            self.assertFalse(accepted(30021,root,index))
            (pending/'completed.json').write_text('{"formal":true}')
            self.assertTrue(accepted(30021,root,index))

    def test_failed_capture_exits_without_export_or_completion_marker(self):
        from collect_square_480 import collect
        from types import SimpleNamespace
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)
            args = SimpleNamespace(isaac_python=Path('/bin/false'), formal=False, reserve_gib=1.)
            with self.assertRaisesRegex(RuntimeError,'before first frame'):
                collect(args, {'seed':30000,'tier':1,'pocket':'F1-1'},path)
            self.assertFalse((path/'training').exists())
            self.assertFalse((path/'completed.json').exists())
            self.assertNotEqual(json.loads((path/'engine.physics.json').read_text())['child_exit_code'],0)
