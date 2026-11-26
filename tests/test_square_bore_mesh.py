import sys
from importlib.util import find_spec
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_bore_mesh import SquareBoreMesh


def prism(contour, height, reverse=False):
    xy = np.array(contour)
    bottom = np.column_stack([xy, np.zeros(len(xy))])
    top = bottom + [0., 0., height]
    triangles = []
    for i in range(len(xy)):
        j = (i+1) % len(xy)
        triangles.extend([[bottom[i],bottom[j],top[j]], [top[j],top[i],bottom[i]]])
    vertices = np.array(triangles)
    return vertices[:,::-1] if reverse else vertices


class BoreMeshTest(unittest.TestCase):
    def setUp(self):
        self.bore = prism([(-2,-2),(2,-2),(2,2),(-2,2)],3,reverse=True)
        self.pin = prism([(-1.99,-1.84),(-1.84,-1.99),(1.84,-1.99),(1.99,-1.84),
                          (1.99,1.84),(1.84,1.99),(-1.84,1.99),(-1.99,1.84)],5)
        self.model = SquareBoreMesh(self.pin, self.bore)

    @unittest.skipUnless(find_spec("scipy"), "requires SciPy hulls")
    def test_tilted_stock_uses_the_projected_bottom_face(self):
        from scipy.spatial.transform import Rotation
        from micromani_square_bore_mesh import stock_footprint
        floor = np.array([[-1.,-1.,0.],[1.,-1.,0.],[1.,1.,0.],[-1.,1.,0.]]) * .002
        local = np.vstack((floor, floor + [0.,0.,.005]))
        world = Rotation.from_euler('xy', [.02,.03], degrees=True).apply(local)
        self.assertEqual(sum(world[:,2] <= world[:,2].min()+1e-9), 1)
        expected = sorted(map(tuple,world[:4,:2]))
        self.assertEqual(sorted(map(tuple,stock_footprint(local,world))), expected)

    def test_an_axial_slice_with_side_offset_and_yaw(self):
        pin = np.eye(4)
        pin[2,3] = .001
        self.assertAlmostEqual(self.model.clearance(pin, np.eye(4)), .01)
        pin[0,3] = .000011
        self.assertAlmostEqual(self.model.clearance(pin, np.eye(4)), -.001)
        pin[0,3] = 0.
        a=np.deg2rad(.2)
        pin[:2,:2]=[[np.cos(a),-np.sin(a)],[np.sin(a),np.cos(a)]]
        self.assertAlmostEqual(self.model.clearance(pin,np.eye(4)), 2-1.99*np.cos(a)-1.84*np.sin(a))
        pin[2,3]=.00301
        self.assertIsNone(self.model.clearance(pin,np.eye(4)))

    def test_clips_edges_even_with_all_vertices_outside_the_bore_slab(self):
        pin=np.eye(4)
        pin[2,3]=-.001
        angle=.012
        pin[:3,:3]=[[np.cos(angle),0,np.sin(angle)],[0,1,0],[-np.sin(angle),0,np.cos(angle)]]
        expected=2-(1.99/np.cos(angle)+4*np.tan(angle))
        self.assertAlmostEqual(self.model.clearance(pin,np.eye(4)),expected)

    def test_stock_floor_uses_material_under_the_footprint_around_a_center_hole(self):
        from micromani_square_bore_mesh import stock_floor_height
        footprint = np.array([[0., 1.], [1., 0.], [0., -1.], [-1., 0.]]) * .002
        support = np.array([[.0003, .0001, .1963], [.001, .0001, .1963],
                            [.0003, .001, .1963]])
        outside = np.array([[.0015, .0015, .196305], [.0025, .0015, .196305],
                            [.0015, .0025, .196305]])
        floor = stock_floor_height(np.array([outside, support, support - [0., 0., .001]]),
                                   footprint, .19631)
        self.assertAlmostEqual(floor, .1963)
        with self.assertRaises(ValueError):
            stock_floor_height(np.array([outside]), footprint, .19631)

    def test_floor_gap_uses_lowest_tilted_corner(self):
        peg = np.eye(4)
        peg[2,3] = .19704
        self.assertAlmostEqual(self.model.floor_gap_mm(peg,.197), .04)
        a = .01
        peg[:3,:3] = [[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]
        self.assertAlmostEqual(self.model.floor_gap_mm(peg,.197), .04-1.99*np.sin(a))

    def test_seat_verdict_checks_the_fixed_floor_even_if_the_holder_moves_with_the_pin(self):
        support = .197
        block = np.eye(4)
        peg = np.eye(4)
        for gap_mm, expected in ((.003,True),(.099,True),(.12,False),(-.001,False)):
            block[2,3] = peg[2,3] = support + gap_mm*.001
            with self.subTest(gap_mm=gap_mm):
                state = self.model.seat_measurement(peg,block,support)
                self.assertAlmostEqual(state['floor_gap_mm'],gap_mm)
                self.assertAlmostEqual(state['wall_gap_mm'],.01)
                self.assertEqual(state['seated'],expected)
        peg[2,3] = block[2,3] = support + .000003
        peg[0,3] = .000011
        self.assertFalse(self.model.seat_measurement(peg,block,support)['seated'])
        block[2,3] += .010
        self.assertFalse(self.model.seat_measurement(peg,block,support)['seated'])
