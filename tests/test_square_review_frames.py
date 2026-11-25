import sys
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_review import select_frames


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
                         {'start':0,'closed':0,'last recorded insert':3})
