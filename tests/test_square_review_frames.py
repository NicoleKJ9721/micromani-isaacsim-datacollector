import json
import tempfile
import sys
from PIL import Image
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_review import review, select_frames


class ReviewFrameTests(unittest.TestCase):
    def test_reviews_the_successful_attempt_and_final_release(self):
        seq=['free_approach','close','pick_retry','close','close','lift','align','insert',
             'withdraw','align','align','insert','insert','release','retreat','return_home']
        self.assertEqual(select_frames(seq),{'start':0,'closed':4,'aligned':10,'inserted':12,'end':15})

    def test_interrupted_close_is_labelled_without_claiming_a_grasp(self):
        self.assertEqual(select_frames(['free_approach','close','close']),
                         {'start':0,'last recorded close':2})

    def test_incomplete_insertion_does_not_claim_seating(self):
        self.assertEqual(select_frames(['close','lift','align','insert','withdraw']),
                         {'start':0,'closed':0,'last recorded insert':3,'last recorded withdraw':4})


    def test_failed_lift_includes_its_last_observed_frame(self):
        self.assertEqual(select_frames(['close','lift','lift']),
                         {'start':0,'closed':0,'last recorded lift':2})

    def test_all_five_camera_streams_are_reviewed_and_synchronized(self):
        with tempfile.TemporaryDirectory() as temp:
            raw=Path(temp)
            episode=raw/'episode_000000'
            episode.mkdir()
            (raw/'session.json').write_text(json.dumps({'episodes':[{'status':'saved','frames':1,
                    'outcome':'failure','directory':episode.name}]}))
            cams=('global','left_wrist','right_wrist','microscope','microscope_roi')
            images={cam:cam+'.png' for cam in cams}
            for name in images.values():
                Image.new('RGB',(16,12)).save(episode/name)
            row={'frame_index':0,'simulation_time':1.,'timestamp':0.,'finger_contact_n':[0.]*4,
                 'images':images,'source_times':dict.fromkeys((*cams,'state','force'),1.)}
            (episode/'expert.jsonl').write_text(json.dumps({'frame_index':0,'sim_time_s':1.,'phase':'close'}))
            frames=episode/'frames.jsonl'
            frames.write_text(json.dumps(row))
            review(raw,raw/'good')
            report=json.loads((raw/'good/keyframes.json').read_text())
            self.assertEqual(set(report['frames']['start']['source_images']),set(cams))
            row['source_times']['right_wrist']-=1/30
            frames.write_text(json.dumps(row))
            with self.assertRaisesRegex(ValueError,'unsynchronized'):
                review(raw,raw/'bad')
