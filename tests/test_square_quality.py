import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_quality import held_square, square_bore_clearance


class SquareQualityTests(unittest.TestCase):
    def test_exposure_uses_nearest_contact_on_either_finger(self):
        result = held_square(np.eye(4), [0, 0, 1], [[[0, .002, .0041]], [[0, -.002, .0031]]])
        self.assertAlmostEqual(result['exposed_mm'], 3.1)
        self.assertFalse(result['passed'])

    def test_two_fingers_real_exposure_and_tilt(self):
        contacts = [[[0, .002, .0035]], [[0, -.002, .004]]]
        self.assertTrue(held_square(np.eye(4), [0, 0, -1], contacts)['passed'])
        self.assertFalse(held_square(np.eye(4), [0, 0, 1], [contacts[0], []])['passed'])
        self.assertFalse(held_square(np.eye(4), [0, 1, 0], contacts)['passed'])

    def test_bore_boundary_when_aligned_offset_and_rotated(self):
        peg = np.eye(4)
        peg[2, 3] = .001
        self.assertAlmostEqual(square_bore_clearance(peg, np.eye(4), 3.98), .01)
        peg[0, 3] = .00002
        self.assertAlmostEqual(square_bore_clearance(peg, np.eye(4), 3.98), -.01)
        theta = np.deg2rad(2)
        peg[:2, :2] = [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]]
        self.assertLess(square_bore_clearance(peg, np.eye(4), 3.98), -.02)
        peg[2, 3] = .004
        self.assertIsNone(square_bore_clearance(peg, np.eye(4), 3.98))
