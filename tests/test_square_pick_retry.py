import sys
from pathlib import Path
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_reach import jaw_offset_xy_mm, pickup, plan_square_pickup, reachable_pick_offset, pick_half_opening_m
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

    def test_l1_off_axis_stock_keeps_position_and_gets_a_reachable_pick(self):
        base=np.eye(4)
        site=np.array([-.050477184,-.097985620,.2005])
        yaw=.985072765
        self.assertIsNone(pickup(base,site,yaw,'left',True))
        solution=plan_square_pickup(base,site,yaw)
        self.assertLess(abs(solution['planned_yaw_deg']-yaw),1.)
        self.assertGreaterEqual(solution['action'][0],0.)
        np.testing.assert_allclose(solution['target_m'],site+np.array(solution['center_offset_mm'])*.001)
        self.assertLess(abs(solution['tilt_deg']),2.)

    def test_known_square_width_allows_centered_grips_at_the_f13_rail_end(self):
        for x, y, yaw in [(-.0504504554, -.1179696992, .440781814),
                          (-.0505337939, -.1179987639, .254444152)]:
            site = np.array([x, y, .2004999936])
            result = plan_square_pickup(np.eye(4), site, yaw, width_mm=3.95)
            np.testing.assert_allclose(result['center_offset_mm'], 0., atol=1e-8)
            np.testing.assert_allclose(result['target_m'], site, atol=1e-10, rtol=0.)
            self.assertAlmostEqual(result['action'][0], .0002, places=8)
            self.assertAlmostEqual(result['tilt_deg'], -1.55)
            angle = np.deg2rad(abs(result['planned_yaw_deg'] - yaw))
            self.assertLess(3.95 * (np.cos(angle) + np.sin(angle)), 4.2)
            self.assertLess(result['fk_residual_um'], .01)

    def test_f12_loaded_carry_has_tilt_margin_and_clear_descending_fingers(self):
        site = np.array([-.05050022155, -.10803182423, .20049999356])
        yaw = -.25588824037
        plan = plan_square_pickup(np.eye(4), site, yaw, width_mm=3.95)
        self.assertLessEqual(abs(plan['tilt_deg']), 1.55)
        np.testing.assert_allclose(plan['target_m'], site, atol=1e-10, rtol=0.)
        self.assertGreaterEqual(plan['action'][0], .0002 - 1e-10)
        error = np.deg2rad(abs(plan['planned_yaw_deg'] - yaw))
        self.assertLess(3.95 * (np.cos(error) + np.sin(error)), 4.2)

    def test_scheduled_displacement_reverses_at_rail_end(self):
        base=np.eye(4)
        q=np.array(pickup(base,np.array([.008,-.1,.2012]),.8,'left',False)['action'])
        q[0]=0.
        req=jaw_offset_xy_mm(base,q,-.47)
        self.assertLess(req[0],0.)
        result=reachable_pick_offset(base,q,-.47,np.eye(3))
        np.testing.assert_allclose(result,-req)
        self.assertAlmostEqual(np.linalg.norm(result),.47)

    def test_opening_matches_drawing_and_clears_the_scheduled_displacement(self):
        for width in (3.95, 3.98, 3.99):
            self.assertAlmostEqual(2000*pick_half_opening_m(width,0.),4.2)
            for displacement in (-.5, .3):
                half=pick_half_opening_m(width,displacement)*1000
                self.assertAlmostEqual(half-width/2-abs(displacement),.12)

    def test_detects_unilateral_contact_only_while_gap_is_wider_than_pin(self):
        self.assertTrue(early_single_contact([0.,.003],.0024,3.98))
        self.assertFalse(early_single_contact([0.,0.],.0024,3.98))
        self.assertFalse(early_single_contact([.01,.02],.0024,3.98))
        self.assertFalse(early_single_contact([0.,.003],.0020082,3.98))

    def test_rail_end_pick_can_center_on_f11_without_moving_the_stock(self):
        site=np.array([-.0505450889,-.09803264588,.20049999356])
        yaw=-.598404019637
        solution=plan_square_pickup(np.eye(4),site,yaw)
        np.testing.assert_allclose(solution['target_m'],site,atol=1e-7,rtol=0.)
        self.assertLessEqual(abs(solution['tilt_deg']),1.5)
        self.assertLess(abs(solution['planned_yaw_deg']-yaw),1.)
