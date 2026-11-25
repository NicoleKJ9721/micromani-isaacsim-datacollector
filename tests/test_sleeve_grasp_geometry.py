import sys
import unittest
import numpy as np
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'isaacsim_tools'))
from micromani_grasp_audit import accepted, contact_features


class SleeveGraspTests(unittest.TestCase):
    def setUp(self):
        self.rows = {f'finger{i}_{kind}': dict(overlap_steps=[], final_flange_gap_um=5., seated_flange_gap_um=.5)
                     for i in (1, 2) for kind in ('visual', 'collision')}

    def test_rejects_single_transient_intersection_in_either_finger(self):
        self.assertTrue(accepted(self.rows, [0.02, 0.02], 1., 30., [True, True]))
        for row in self.rows.values():
            row['overlap_steps'] = [17]
            self.assertFalse(accepted(self.rows, [0.02, 0.02], 1., 30., [True, True]))
            row['overlap_steps'] = []

    def test_requires_both_fingers_and_release_control(self):
        for force, drop, contact in [([.01, 0], 30., [True, True]),
                                     ([.01, .02], 0., [True, True]),
                                     ([.01, .02], 30., [True, False])]:
            self.assertFalse(accepted(self.rows, force, 1., drop, contact))

    def test_cylinder_end_circle_and_flange_face_are_distinct_contacts(self):
        reading = dict(xyz=[[.0025, 0, .00120001], [.003, 0, .00050001]],
                       normals=[[1, 0, 0], [0, 0, 1]], collider=['/Barrel', '/Flange'])
        self.assertEqual(contact_features(np.eye(4), .5, [reading]),
                         [dict(outer_barrel=True, flange_plane=True)])
        reading['collider'] = ['/Flange', '/Barrel']
        self.assertEqual(contact_features(np.eye(4), .5, [reading]),
                         [dict(outer_barrel=False, flange_plane=False)])
