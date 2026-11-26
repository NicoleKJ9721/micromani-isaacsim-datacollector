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

    def test_batch_review_draws_three_formal_demonstrations_independent_of_listing_order(self):
        from micromani_square_review import sample_batch
        trials=[dict(seed=i,accepted=True,trial=str(i)) for i in range(25)]
        trials.append(dict(seed=99,accepted=False,trial='failed'))
        batch={'batch':1,'trials':trials}
        chosen=sample_batch(batch)
        self.assertEqual(len({x['seed'] for x in chosen}),3)
        self.assertTrue(all(x['accepted'] for x in chosen))
        self.assertEqual(chosen,sample_batch(dict(batch,trials=trials[::-1])))

    def test_batch_review_cannot_claim_three_examples_from_two_accepted_trials(self):
        from micromani_square_review import sample_batch
        rows=[dict(seed=i,accepted=i<2,trial=str(i)) for i in range(4)]
        with self.assertRaisesRegex(ValueError,'three accepted'):
            sample_batch(dict(batch=1,trials=rows))

    def test_batch_renders_fifteen_sheets_and_does_not_publish_an_incomplete_review(self):
        from micromani_square_review import review_batch
        with tempfile.TemporaryDirectory() as tmp:
            base=Path(tmp); trials=[]
            for seed in range(3):
                trial=base/str(seed);raw=trial/'raw';ep=raw/'episode_000000'
                ep.mkdir(parents=True)
                meta=dict(status='saved',frames=7,directory=ep.name,outcome='success',
                          randomization={'seed':seed},quality={'counted_as_accepted_demonstration':True})
                (raw/'session.json').write_text(json.dumps({'episodes':[meta]}))
                Image.new('RGB',(16,12),(seed,40,82)).save(ep/'frame.png')
                cams=('global','left_wrist','right_wrist','microscope','microscope_roi')
                with (ep/'frames.jsonl').open('w') as public,(ep/'expert.jsonl').open('w') as expert:
                    for i,phase in enumerate(['free_approach','close','lift','align','insert','release','return_home']):
                        stamp=i/30
                        public.write(json.dumps(dict(frame_index=i,simulation_time=stamp,timestamp=stamp,
                            source_times=dict.fromkeys((*cams,'state','force'),stamp),
                            finger_contact_n=[0.]*4,images=dict.fromkeys(cams,'frame.png')))+'\n')
                        expert.write(json.dumps(dict(frame_index=i,phase=phase,sim_time_s=stamp))+'\n')
                trials.append(dict(seed=seed,trial=str(trial),accepted=True))
            report=base/'report.json'
            report.write_text(json.dumps(dict(batch=3,trials=trials)))
            out=base/'keyframes'; review_batch(report,out)
            self.assertEqual(len(list(out.glob('*/*.png'))),15)
            index=json.loads((out/'selection.json').read_text())
            self.assertEqual({r['seed'] for r in index['trials']},{0,1,2})
            meta['outcome']='failure'
            (raw/'session.json').write_text(json.dumps({'episodes':[meta]}))
            with self.assertRaisesRegex(ValueError,'incomplete formal'):
                review_batch(report,base/'invalid')
            self.assertFalse((base/'invalid').exists())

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
