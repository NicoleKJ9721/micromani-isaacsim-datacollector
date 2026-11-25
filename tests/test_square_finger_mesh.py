import sys
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))


class SquareMeshTests(unittest.TestCase):
    def test_two_fingers_and_both_surface_types_use_independent_poses(self):
        try:
            from micromani_square_finger_mesh import SquareFingerMeshes
        except ModuleNotFoundError as e:
            if e.name == 'warp':
                self.skipTest('requires the Isaac Warp installation')
            raise
        square = np.array([[0.,0.,0.], [.004,0.,0.], [0.,.004,0.]])
        finger = np.array([[.001,.001,-.001],[.001,.001,.001],[.002,.001,.001]])
        other = finger.copy()
        other[:,0] += .02
        detector = SquareFingerMeshes(square, [(finger,other),(finger,finger)])
        poses = np.zeros((2, 3, 7))
        poses[:,:,3] = 1.
        poses[0,1,0] = .02
        poses[1,2,0] = .02
        found = detector.intersections(poses)
        self.assertEqual(found['finger1_visual'], [1])
        self.assertEqual(found['finger1_collision'], [])
        self.assertEqual(found['finger2_visual'], [0])
        self.assertEqual(found['finger2_collision'], [0])
