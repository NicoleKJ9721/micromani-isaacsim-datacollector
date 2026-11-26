import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_quality import held_square, square_bore_clearance, square_contact_patch


class SquareQualityTests(unittest.TestCase):
    def test_contact_patch_keeps_loaded_peg_contacts_in_peg_coordinates(self):
        peg = np.eye(4)
        peg[:3,:3] = [[0,-1,0],[1,0,0],[0,0,1]]
        peg[:3,3] = [.008,-.100,.200]
        point = peg[:3,3] + peg[:3,:3] @ np.array([.00199,0,.0042])
        source = dict(body0='finger',body1='peg',position=point,normal=[0,1,0],impulse=[0,3e-5,4e-5])
        active = [source, dict(source,body0='peg',body1='finger',impulse=[0,0,1e-5]),
                  dict(source,body1='table'),dict(source,impulse=[0,0,0])]
        points, force, patch = square_contact_patch(active,'peg',peg,1000)
        np.testing.assert_allclose(points,[point,point])
        self.assertAlmostEqual(force,.060)
        self.assertEqual([item['peg_is_body0'] for item in patch],[False,True])
        np.testing.assert_allclose(patch[0]['point_peg_mm'],[1.99,0,4.2],atol=1e-9)
        np.testing.assert_allclose(patch[0]['raw_impulse_world_Ns'],source['impulse'])
        self.assertEqual(square_contact_patch([], 'peg',peg,1000),([],0.,[]))

    def test_exposure_uses_nearest_contact_on_either_finger(self):
        result = held_square(np.eye(4), [0, 0, 1], [[[0, .002, .0041]], [[0, -.002, .0031]]])
        self.assertAlmostEqual(result['exposed_mm'], 3.1)
        self.assertFalse(result['passed'])

    def test_actual_finger_geometry_can_extend_below_both_loaded_contacts(self):
        from micromani_square_quality import free_pin_lengths_mm
        # Pin axis is world X. The local insertion end is 0.2 mm above the CAD origin.
        pin=np.eye(4);pin[:3,3]=[.04,.08,.12]
        pin[:3,:3]=[[0,0,1],[1,0,0],[0,1,0]]
        first=np.eye(4);first[:3,3]=pin[:3,3]+[.004,0.,0.]
        second=first.copy();second[0,3]+=.0004
        hull=np.array([[-.001,0.,0.],[.001,0.,0.]])
        contact=pin[:3,3]+[.0043,0.,0.]
        self.assertTrue(held_square(pin,[1,0,0],[[contact],[contact]])['passed'])
        np.testing.assert_allclose(free_pin_lengths_mm(pin,.2,[first,second],[hull,hull]),[2.8,3.2])


    def test_two_fingers_real_exposure_and_tilt(self):
        contacts = [[[0, .002, .0035]], [[0, -.002, .004]]]
        self.assertTrue(held_square(np.eye(4), [0, 0, -1], contacts)['passed'])
        self.assertFalse(held_square(np.eye(4), [0, 0, 1], [contacts[0], []])['passed'])
        self.assertFalse(held_square(np.eye(4), [0, 1, 0], contacts)['passed'])

    def test_hold_uses_the_worse_angle_of_the_two_measured_fingers(self):
        contacts=[[[0.,.002,.0036]],[[0.,-.002,.0036]]]
        for angle,passed in ((1.9,True),(2.1,False)):
            a=np.deg2rad(angle)
            result=held_square(np.eye(4),[[0.,0.,-1.],[np.sin(a),0.,-np.cos(a)]],contacts)
            np.testing.assert_allclose(result['finger_axis_errors_deg'],[0.,angle],atol=1e-9)
            self.assertAlmostEqual(result['axis_error_deg'],angle)
            self.assertEqual(result['passed'],passed)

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

    def test_square_pick_height_keeps_slow_descent_and_lift_relative_to_tray(self):
        from micromani_square_reach import square_pick_heights
        np.testing.assert_allclose(square_pick_heights(.198,2.5),[.2008,.2005,.2035])
        np.testing.assert_allclose(square_pick_heights(.198,2.15),[.20045,.20015,.20315])
        for edge in (1.99,2.81,float('nan')):
            with self.assertRaises(ValueError):
                square_pick_heights(.198,edge)

class SquareTrayPartSpeedTests(unittest.TestCase):
    def test_transient_speed_on_a_third_part_is_attributed_to_its_physics_step(self):
        from micromani_square_quality import TrayPartSpeeds
        names = ['block','unhandled_stock','peg']
        check = TrayPartSpeeds(names)
        velocities = np.zeros((3,6))
        velocities[:,3:] = 20.
        self.assertTrue(check.observe(velocities,1919))
        velocities[1,:3] = [.0,.12,.16]
        self.assertFalse(check.observe(velocities,1920))
        velocities[1,:3] = 0.
        check.observe(velocities,1921)
        summary = check.report()
        self.assertEqual((summary['checked_steps'],summary['body_count']),(3,3))
        self.assertEqual((summary['peak_part'],summary['peak_step']),('unhandled_stock',1920))
        self.assertAlmostEqual(summary['maximum_m_s'],.2)

    def test_missing_and_nonfinite_physics_rows_cannot_pass(self):
        from micromani_square_quality import TrayPartSpeeds
        check = TrayPartSpeeds(['a','b'])
        with self.assertRaises(ValueError):
            check.observe(np.zeros((1,6)),3)
        data=np.zeros((2,6));data[1,0]=float('nan')
        with self.assertRaises(ValueError):
            check.observe(data,3)
