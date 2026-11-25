import math
import unittest
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).parent / 'manual'))
from contact_fixture import axial_force, tip_and_tilt


class FixtureTests(unittest.TestCase):
    def test_force_cap_and_release(self):
        self.assertEqual(axial_force(-1., 0., 1., 2., .1), -.1)
        self.assertEqual(axial_force(0., 0., 1., 2., .1), 0.)
        self.assertAlmostEqual(axial_force(.01, 0., 1., 2., .1), .01)

    def test_yaw_does_not_change_tip_or_tilt(self):
        quat = [math.sqrt(.5), 0., 0., math.sqrt(.5)]
        tip, tilt = tip_and_tilt([0., 0., 0.], quat, [1., 0., 0., 0.], -.001)
        self.assertAlmostEqual(tip[2], -.001)
        self.assertAlmostEqual(tilt, 0.)

    def test_tilt_moves_the_tip(self):
        quat = [math.sqrt(.5), 0., math.sqrt(.5), 0.]
        tip, tilt = tip_and_tilt([0., 0., 0.], quat, [1., 0., 0., 0.], -.001)
        self.assertAlmostEqual(tip[0], -.001)
        self.assertAlmostEqual(tip[2], 0.)
        self.assertAlmostEqual(tilt, 90.)
