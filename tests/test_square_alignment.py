import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_reach import square_alignment_target, pickup
from micromani_robot_calibration import tcp
from micromani_home_geometry import rot as axis_rotation
from micromani_square_quality import axial_sweep_clearance


def rxyz(x,y,z):
    return (axis_rotation([0,0,1],np.deg2rad(z)) @ axis_rotation([0,1,0],np.deg2rad(y))
            @ axis_rotation([1,0,0],np.deg2rad(x)))


class SquareAlignmentTests(unittest.TestCase):
    def test_aligns_tilt_and_yaw_about_held_peg_at_all_three_sizes(self):
        base=np.eye(4)
        start=np.array(pickup(base,np.array([.008,-.1,.211]),0,'left',False)['action'])
        block=np.eye(4)
        block[:3,3]=[.008,-.1,.197]
        block[:3,:3]=rxyz(.15,-.2,.6)
        for width in [3.95,3.98,3.99]:
            peg=np.eye(4); peg[:3,3]=[.0083,-.1004,.210]
            peg[:3,:3]=block[:3,:3]@rxyz(1.65,-.6,89.)
            plan=square_alignment_target(start,base,peg,block)
            achieved=tcp(plan,'left')@np.linalg.inv(tcp(start,'left'))@peg
            np.testing.assert_allclose(achieved[:3,3],peg[:3,3],atol=1e-8)
            rot=block[:3,:3].T@achieved[:3,:3]
            np.testing.assert_allclose(rot,rxyz(0,0,90),atol=1e-6)
            achieved[:3,3]=block[:3,3]+block[:3,2]*.0032
            self.assertAlmostEqual(axial_sweep_clearance(achieved,block,width), (4-width)/2,places=5)
            self.assertEqual(plan[6],start[6])
            np.testing.assert_array_equal(plan[7:],start[7:])

    def test_rejects_lateral_or_tilted_approach_before_stock_enters_hole(self):
        block=np.eye(4);peg=np.eye(4);peg[2,3]=.0032
        self.assertAlmostEqual(axial_sweep_clearance(peg,block,3.98),.01,places=7)
        peg[0,3]=.000015
        self.assertLess(axial_sweep_clearance(peg,block,3.98),0)
        peg[0,3]=0
        peg[:3,:3]=rxyz(1.85,0,0)
        self.assertLess(axial_sweep_clearance(peg,block,3.95),0)

    def test_centers_the_swept_section_of_a_tilted_peg_in_a_rotated_bore(self):
        from micromani_square_quality import square_entry_target
        block=np.eye(4)
        block[:3,:3]=rxyz(1.,-2.,37.)
        block[:3,3]=[.008,-.1,.197]
        peg=block.copy()
        peg[:3,:3]=block[:3,:3]@rxyz(0.,.22,0.)
        peg[:3,3]=block[:3,3]+block[:3,2]*.007
        target,margin=square_entry_target(peg,block,3.98)
        centered=peg.copy()
        centered[:3,3]=block[:3,3]+block[:3,2]*.0032
        self.assertLess(axial_sweep_clearance(centered,block,3.98,seat_gap_mm=0.),0.)
        self.assertGreater(margin,.004)
        centered[:3,3]=target
        self.assertAlmostEqual(axial_sweep_clearance(centered,block,3.98,seat_gap_mm=0.),margin,places=10)
        self.assertAlmostEqual((target-block[:3,3])@block[:3,2],.0032,places=10)
        self.assertLess((target-block[:3,3])@block[:3,0],0.)

    def test_centering_cannot_fit_a_square_turned_across_the_rim(self):
        from micromani_square_quality import square_entry_target
        block=np.eye(4);peg=np.eye(4)
        peg[:3,:3]=rxyz(0.,0.,3.)
        target,margin=square_entry_target(peg,block,3.98)
        np.testing.assert_allclose(target,[0.,0.,.0032],atol=1.e-12)
        self.assertLess(margin,0.)

class SquareTransitHeightTests(unittest.TestCase):
    def test_transit_uses_live_neighbour_and_excludes_held_stock(self):
        from micromani_square_reach import square_transit_height
        bounds=np.array([[[-.002,-.002,0.],[.002,.002,.005]],
                         [[-.004,-.001,0.],[.004,.001,.040]],
                         [[-.002,-.002,0.],[.002,.002,.003]]])
        # The second solid lies on its side. Its world-space top is 0.206 + 0.004 m.
        z=np.array([.28,.206,.199])
        up=np.array([[0.,0.,1.],[1.,0.,0.],[0.,0.,1.]])
        r=square_transit_height(bounds,z,up,0,.198)
        self.assertAlmostEqual(r['highest_obstacle_m'],.210)
        self.assertGreater(r['peg_origin_m']-r['motion_allowance_m'],.21299999)
        # With the held pin tilted, the origin must rise by its protruding lower corner.
        up[0]=[1.,0.,0.]
        tilted=square_transit_height(bounds,z,up,0,.215)
        self.assertAlmostEqual(tilted['highest_obstacle_m'],.215)
        self.assertAlmostEqual(tilted['peg_origin_m']-tilted['motion_allowance_m'],.220)
