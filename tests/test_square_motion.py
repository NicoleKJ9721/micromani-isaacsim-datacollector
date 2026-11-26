import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_motion import SquareStroke
from micromani_motion import JointMotion


class SquareStrokeTests(unittest.TestCase):
    def test_loaded_turn_uses_only_the_profile_for_the_picked_square_pocket(self):
        from micromani_square_motion import SquareLoadedTurn
        import json
        path=Path(__file__).resolve().parents[1]/'config/square_contact_replay_reference.json'
        replay=json.loads(path.read_text())
        q=np.zeros(14);q[6]=.001978
        baseline=SquareLoadedTurn.from_replay(None,'F2-3')
        selected=SquareLoadedTurn.from_replay(replay,'F2-3')
        self.assertEqual(SquareLoadedTurn.from_replay(replay,'F3-1'),baseline)
        self.assertEqual(SquareLoadedTurn.from_replay({},'F2-3'),baseline)
        self.assertAlmostEqual(selected.jaw_target(q)[6],.001974)
        self.assertAlmostEqual(q[6],.001978)
        for angle,travel in ((1.,.1),(.1,1.6)):
            self.assertEqual(selected.duration(angle,travel),2*baseline.duration(angle,travel))

    def test_slow_insertion_has_constant_cruise_and_stops_at_both_ends(self):
        delta=np.zeros(14);delta[2]=-.00316
        profile=SquareStroke(delta,.00316/.00018)
        t=np.linspace(0,profile.duration,20001)
        x=np.array([profile.fraction(i) for i in t])
        dt=t[1]-t[0]; velocity=np.diff(x)*abs(delta[2])/dt
        self.assertAlmostEqual(x[0],0)
        self.assertAlmostEqual(x[-1],1)
        self.assertLess(profile.duration,19.)
        self.assertLess(velocity[0],1e-7)
        self.assertLess(velocity[-1],1e-7)
        self.assertGreater(np.mean(np.isclose(velocity,.00018,rtol=1e-5)),.8)
        self.assertLessEqual(velocity.max(),.000180001)

    def test_rotary_velocity_and_acceleration_respect_axis_limits(self):
        delta=np.zeros(14);delta[3]=.15;delta[5]=.08;delta[2]=.007
        profile=SquareStroke(delta,.05)
        t=np.linspace(0,profile.duration,4001);dt=t[1]-t[0]
        fraction=np.array([profile.fraction(i) for i in t])
        velocity=np.diff(fraction[:,None]*delta,axis=0)/dt
        accel=np.diff(velocity,axis=0)/dt
        self.assertTrue(np.all(np.abs(velocity)<=np.array(JointMotion.velocity)+1e-7))
        self.assertTrue(np.all(np.abs(accel)<=np.array(JointMotion.acceleration)+1e-6))
