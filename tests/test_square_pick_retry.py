import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_reach import jaw_offset_xy_mm, pickup
from micromani_square_quality import early_single_contact
from micromani_robot_calibration import frames


class SquarePickRetryTests(unittest.TestCase):
    def test_offset_follows_finger_motion_in_tray_plane(self):
        for yaw in (-.8,0.,.8):
            base=np.eye(4)
            q=np.array(pickup(base,np.array([.008,-.1,.2012]),yaw,'left',False)['action'])
            shifted=q.copy();shifted[6]+=.0002
            key='link_finger1_left'
            direction=(frames(shifted)[key][:2,3]-frames(q)[key][:2,3])
            got=jaw_offset_xy_mm(base,q,-.47)
            np.testing.assert_allclose(got,-.47*direction/np.linalg.norm(direction),atol=1e-9)
            self.assertGreater(abs(got[1]),.469)

    def test_detects_unilateral_contact_only_while_gap_is_wider_than_pin(self):
        self.assertTrue(early_single_contact([0.,.003],.0024,3.98))
        self.assertFalse(early_single_contact([0.,0.],.0024,3.98))
        self.assertFalse(early_single_contact([.01,.02],.0024,3.98))
        self.assertFalse(early_single_contact([0.,.003],.0020082,3.98))
