"""真实 LeRobot 文件往返测试；数据为合成夹具，不代表物理验收。"""
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
from PIL import Image
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_episode import EpisodeSession
from micromani_sim_contract import SimContract,CAMERA_KEYS,V3_VERSION
from micromani_export_session import export_session
from test_sim_recording import config

class ExportTests(unittest.TestCase):
    def test_real_lerobot_roundtrip_and_preserved_output_on_bad_input(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        with tempfile.TemporaryDirectory() as tmp:
            root=Path(tmp)/'raw'; out=Path(tmp)/'export'
            c=SimContract(config(), version=V3_VERSION); s=EpisodeSession(root,c,fps=30,task='synthetic fixture',stage='test')
            buf=io.BytesIO(); Image.new('RGB',(640,480),(10,20,30)).save(buf,format='PNG')
            for index in range(3):
                s.start()
                for i in range(2):
                    t=index+i/30
                    q=[.01,.02,.03,.1,.02,.3,.004]*2
                    s.append(sim_time=t,state=q,action=q,force=list(range(12)),images={k:buf.getvalue() for k in CAMERA_KEYS},
                      source_times={k:t for k in ('state','force',*CAMERA_KEYS)},action_time=t,action_source='synthetic_fixture')
                if index==1: s.discard()
                else: s.save('success' if index==0 else 'failure')
            s.finish()
            before={str(p.relative_to(root)):p.read_bytes() for p in root.rglob('*') if p.is_file()}
            report=export_session(root,out,'micromani/test')
            self.assertEqual(report['frames'],4); self.assertEqual(report['episodes'],2)
            d=LeRobotDataset('micromani/test',root=out,return_uint8=True)
            np.testing.assert_allclose(np.asarray(d[0]['observation.force_left']),list(range(6,12)))
            self.assertNotIn('observation.pulses',d.features)
            np.testing.assert_allclose(np.asarray(d[0]['observation.state']),c.to_dataset(q),rtol=1e-6)
            info=json.loads((out/'meta/micromani_info.json').read_text())
            self.assertEqual([e['index'] for e in info['episodes']],[0,2])
            self.assertEqual(before,{str(p.relative_to(root)):p.read_bytes() for p in root.rglob('*') if p.is_file()})
            saved=(out/'meta/info.json').read_bytes()
            (root/'episode_000000/images/global/000000.png').write_bytes(b'broken')
            with self.assertRaises(Exception): export_session(root,out,'micromani/test',overwrite=True)
            self.assertEqual(saved,(out/'meta/info.json').read_bytes())

if __name__=='__main__': unittest.main()

class ReplayTests(unittest.TestCase):
    def test_contract_required_and_unknown_never_replayed(self):
        from micromani_replay_lerobot import load_replay_contract
        with tempfile.TemporaryDirectory() as tmp:
            meta=Path(tmp)/'meta'; meta.mkdir(); info=meta/'info.json'
            info.write_text('{}')
            with self.assertRaises(ValueError): load_replay_contract(tmp)
            self.assertIsNone(load_replay_contract(tmp,True))
            info.write_text(json.dumps({'dataContract':{'version':'unknown'}}))
            with self.assertRaises(ValueError): load_replay_contract(tmp,True)
            c=SimContract(config(), version=V3_VERSION); info.write_text(json.dumps({'dataContract':c.metadata()}))
            self.assertEqual(load_replay_contract(tmp).metadata(),c.metadata())

    def test_float32_boundary_roundtrip(self):
        from micromani_lerobot_schema import JOINT_LIMITS,CONTROL_ORDER
        c=SimContract(config(), version=V3_VERSION)
        q=[JOINT_LIMITS[n][1] for n in CONTROL_ORDER]
        decoded=c.to_model(np.asarray(c.to_dataset(q),dtype=np.float32))
        np.testing.assert_allclose(decoded,q,atol=1e-7)

    def test_replay_rejects_invalid_speed_before_connecting(self):
        from unittest.mock import patch
        from micromani_replay_lerobot import parse_args
        for speed in ('0', '-1', 'nan', 'inf'):
            with patch.object(sys, 'argv', ['replay', '--dataset-root', '/unused', '--speed', speed]):
                with self.assertRaises(SystemExit):
                    parse_args()

    def test_rejected_ack_reports_failure_to_caller(self):
        from contextlib import redirect_stdout
        from unittest.mock import MagicMock, patch
        from micromani_replay_lerobot import main
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/'meta').mkdir()
            (root/'meta/info.json').write_text('{}')
            dataset = MagicMock(fps=30)
            dataset.__len__.return_value = 1
            dataset.__getitem__.return_value = {'action': [0.]*14}
            conn = MagicMock()
            conn.__enter__.return_value.makefile.return_value.readline.return_value = b'{"ok":false,"error":"rejected"}\n'
            args = ['replay', '--dataset-root', tmp, '--allow-legacy-model-si', '--report', str(root/'report.json')]
            with patch.object(sys, 'argv', args), patch('socket.create_connection', return_value=conn), \
                    patch('lerobot.datasets.lerobot_dataset.LeRobotDataset', return_value=dataset), redirect_stdout(io.StringIO()):
                self.assertEqual(main(), 1)
            self.assertTrue(json.loads((root/'report.json').read_text())['errors'])

class LegacyExportTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / 'raw'
        folder = self.root / 'episode'
        folder.mkdir(parents=True)
        Image.new('RGB', (640, 480)).save(folder / 'camera.png')
        self.row = dict(frame_index=0, timestamp=0, observation_state=[0.]*14, action=[0.]*14,
                        observation_force_torque=[0.]*12, images=dict.fromkeys(CAMERA_KEYS, 'camera.png'))
        (folder/'frames.jsonl').write_text(json.dumps(self.row)+'\n')
        (self.root/'manifest.json').write_text(json.dumps(dict(fps=30, frames=1, episode_dir='episode')))

    def convert(self, output):
        from unittest.mock import patch
        from micromani_convert_to_lerobot import convert
        with patch.object(sys, 'argv', ['convert', '--raw-session', str(self.root),
                                        '--output-root', str(output), '--overwrite']):
            return convert()

    def test_overlapping_paths_leave_raw_recording_intact(self):
        for output in (self.root/'export', self.root, self.root.parent):
            with self.assertRaisesRegex(ValueError, 'separate'):
                self.convert(output)
            self.assertTrue((self.root/'episode/frames.jsonl').exists())

    def test_failed_overwrite_preserves_previous_export(self):
        from unittest.mock import patch
        output = self.root.parent/'dataset'
        output.mkdir()
        marker = output/'previous'
        marker.write_text('existing dataset')
        with patch('lerobot.datasets.lerobot_dataset.LeRobotDataset.create', side_effect=RuntimeError('test failure')):
            with self.assertRaisesRegex(RuntimeError, 'test failure'):
                self.convert(output)
        self.assertEqual(marker.read_text(), 'existing dataset')

    def test_overwrite_publishes_reloaded_dataset_and_final_sidecar_paths(self):
        output = self.root.parent/'dataset'
        output.mkdir()
        result = self.convert(output)
        self.assertEqual(result['num_frames'], 1)
        self.assertEqual(Path(result['dataset_root']), output)
        for key in ('jsonl','csv','metadata'):
            path = Path(result['force_torque_sidecars'][key])
            self.assertTrue(path.is_relative_to(output) and path.is_file())

    def test_mixed_legacy_force_availability_cannot_drop_whole_feature(self):
        from micromani_convert_to_lerobot import raw_session_has_force_torque
        recorded = {'observation_force_torque': [0.]*12}
        self.assertTrue(raw_session_has_force_torque([recorded]))
        self.assertFalse(raw_session_has_force_torque([{}]))
        with self.assertRaisesRegex(ValueError, 'mixed'):
            raw_session_has_force_torque([recorded, {}])
