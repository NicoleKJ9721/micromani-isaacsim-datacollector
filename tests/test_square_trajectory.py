import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'isaacsim_tools'))
from micromani_square_trajectory import relative_pose, grip_drift, projected_box, insertion_force


class SquareTrajectoryTests(unittest.TestCase):
    def test_motion_in_common_is_not_slip(self):
        peg = np.eye(4)
        peg[:3, 3] = [.04, -.05, .2]
        finger = np.eye(4)
        start = relative_pose(finger, peg)
        motion = np.array([[0,-1,0,.01],[1,0,0,.02],[0,0,1,.03],[0,0,0,1]])
        np.testing.assert_allclose(grip_drift(start, relative_pose(motion @ finger, motion @ peg)), [0,0], atol=1e-9)
        peg[2,3] += .00011
        np.testing.assert_allclose(grip_drift(start, relative_pose(finger, peg)), [.11,0])
        theta = np.deg2rad(1.2)
        peg[:2,:2] = [[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]]
        self.assertAlmostEqual(grip_drift(start, relative_pose(finger, peg))[1], 1.2)

    def test_projection_checks_corners_and_rejects_points_behind_camera(self):
        camera = dict(eye=[0,-1,0], target=[0,0,0], resolution=[200,100],
                      horizontal_aperture_mm=2, vertical_aperture_mm=1, focal_length_mm=1)
        pose = np.eye(4)
        inside = projected_box(pose, 100, 50, camera)
        self.assertTrue(inside['in_frame'])
        self.assertLess(inside['bounds_px'][0], 100)
        pose[0,3] = .98
        self.assertFalse(projected_box(pose, 100, 50, camera)['in_frame'])
        pose[1,3] = -2
        self.assertFalse(projected_box(pose, 100, 50, camera)['in_frame'])

    def test_force_uses_three_axes_with_stationary_tare(self):
        baseline = [[-1.31,0,0],[-1.3,0,0],[-1.29,0,0]]
        self.assertAlmostEqual(insertion_force(baseline, [[-1.3,.3,.4]]), .5)
        with self.assertRaises(ValueError):
            insertion_force([], [[0,0,0]])
