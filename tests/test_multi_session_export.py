import io
import json
from pathlib import Path
import sys
import tempfile
import unittest

from PIL import Image
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_episode import EpisodeSession
from micromani_export_session import export_sessions
from micromani_sim_contract import SimContract,V3_VERSION
from micromani_lerobot_schema import DEFAULT_HOME_ACTION
from test_sim_recording import config


class MultiSessionExportTests(unittest.TestCase):
    def source(self,base,name,load,task='square fixture'):
        root=base/name
        contract=SimContract(config(),version=V3_VERSION)
        s=EpisodeSession(root,contract,fps=30,task=task,stage='test')
        s.start(extra={'randomization':{'seed':load}})
        for i in range(2):
            stamp=i/30
            im=io.BytesIO()
            Image.new('RGB',(640,480),(load,20,i)).save(im,format='PNG')
            s.append(sim_time=stamp,state=DEFAULT_HOME_ACTION,action=DEFAULT_HOME_ACTION,
                     force=[float(load)]*12,images={c:im.getvalue() for c in contract.camera_keys},
                     source_times=dict.fromkeys(('state','force',*contract.camera_keys),stamp),
                     action_time=stamp,action_source='synthetic_fixture')
        s.save('failure');s.finish()
        return root

    def test_two_distinct_recordings_preserve_source_and_episode_boundaries(self):
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp)
            roots=[self.source(base,'a',10),self.source(base,'b',60)]
            out=base/'out'
            result=export_sessions(roots,out,'local/square_test')
            self.assertEqual((result['episodes'],result['frames']),(2,4))
            d=LeRobotDataset('local/square_test',root=out,return_uint8=True)
            self.assertEqual([int(d[i]['episode_index']) for i in range(4)],[0,0,1,1])
            self.assertEqual([float(d[i]['observation.force_left'][0]) for i in range(4)],[10.,10.,60.,60.])
            meta=json.loads((out/'meta/micromani_info.json').read_text())
            self.assertEqual([e['rawSession'] for e in meta['episodes']],[str(r) for r in roots])
            self.assertEqual([e['outcome'] for e in meta['episodes']],['failure','failure'])
            self.assertEqual([e['lerobotEpisodeIndex'] for e in meta['episodes']],[0,1])
            self.assertEqual([e['index'] for e in meta['episodes']],[0,0])

    def test_video_export_streams_two_episodes_without_intermediate_pngs(self):
        from unittest.mock import patch
        from lerobot.datasets.dataset_writer import DatasetWriter
        with tempfile.TemporaryDirectory() as tmp:
            base = Path(tmp)
            roots = [self.source(base, 'a', 10), self.source(base, 'b', 60)]
            with patch.object(DatasetWriter, '_save_image', side_effect=AssertionError('wrote a temporary PNG')):
                report = export_sessions(roots, base/'out', 'local/stream_test', image_dtype='video')
            self.assertTrue(report['reload_verified'])
            self.assertEqual(report['frames'], 4)
            self.assertEqual(report['decoded_camera_images'], 4 * len(SimContract(config(), version=V3_VERSION).camera_keys))

    def test_duplicate_sources_or_different_tasks_do_not_create_output(self):
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp);a=self.source(base,'a',10);b=self.source(base,'b',20,task='different')
            for roots,msg in (([a,a],'duplicate'),([a,b],'task')):
                with self.assertRaisesRegex(ValueError,msg):
                    export_sessions(roots,base/'out','local/square_test')
                self.assertFalse((base/'out').exists())
