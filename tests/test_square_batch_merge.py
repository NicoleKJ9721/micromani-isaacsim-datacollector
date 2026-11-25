import json
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
import test_multi_session_export as fixtures
from micromani_export_session import export_sessions


class MergeVideoBatchesTests(unittest.TestCase):
    def test_merges_exported_videos_after_raw_images_are_archived(self):
        from micromani_merge_batches import merge_batches
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp)
            sources=[]
            for name,load in [('a',10),('b',30)]:
                raw=fixtures.MultiSessionExportTests().source(base,name,load)
                batch=base/(name+'_batch')
                export_sessions([raw],batch,'local/'+name,image_dtype='video')
                (raw/'episode_000000'/'images').rename(base/(name+'_archived'))
                sources.append(batch)
            out=base/'combined'
            summary=merge_batches(sources,out,'local/combined')
            self.assertEqual(summary['frames'],4)
            self.assertEqual(summary['episodes'],2)
            self.assertEqual(summary['verified_video_files'],6)
            merged=json.loads((out/'meta/micromani_info.json').read_text())
            self.assertEqual([e['lerobotEpisodeIndex'] for e in merged['episodes']],[0,1])
            self.assertEqual([e['outcome'] for e in merged['episodes']],['failure','failure'])
            self.assertEqual((out/'provenance/episode_000001.jsonl').read_bytes(),
                             (sources[1]/'provenance/episode_000000.jsonl').read_bytes())
            with self.assertRaisesRegex(ValueError,'duplicate'):
                merge_batches([sources[0],sources[0]],base/'bad','local/bad')
            self.assertFalse((base/'bad').exists())
