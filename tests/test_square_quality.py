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

    def test_unload_only_after_measured_floor_approach_with_two_loaded_fingers(self):
        from micromani_square_quality import ready_to_unload
        self.assertTrue(ready_to_unload(.00302,.0061,[.0316,.0328]))
        for bottom,wall,loads in ((.04,.006,[.03,.03]),(-.0001,.005,[.03,.03]),
                                  (.003,-.0001,[.03,.03]),(.003,None,[.03,.03]),
                                  (.003,.006,[.0,.03])):
            with self.subTest(bottom=bottom,wall=wall,loads=loads):
                self.assertFalse(ready_to_unload(bottom,wall,loads))

class SquarePickBandEvidenceTests(unittest.TestCase):
    def test_requires_both_real_lower_edges_at_the_stock_pick_height(self):
        from micromani_square_quality import pick_band_evidence
        left=np.eye(4);right=np.eye(4)
        left[:3,3]=[0,0,.2005];right[:3,3]=[0,0,.2008]
        # A nominally level TCP can still have one finger below the band.
        edges=[np.array([[0.,0.,-.00055],[0.,0.,.001]]),np.array([[0.,0.,-.0002]])]
        evidence=pick_band_evidence([left,right],edges,.198)
        np.testing.assert_allclose(evidence['lower_edges_above_tray_mm'],[1.95,2.6])
        self.assertFalse(evidence['inside_pick_band'])
        left[2,3]+=.0002
        self.assertTrue(pick_band_evidence([left,right],edges,.198)['inside_pick_band'])
