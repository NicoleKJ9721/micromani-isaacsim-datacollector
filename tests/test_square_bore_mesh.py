import sys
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

    def test_floor_gap_uses_lowest_tilted_corner(self):
        peg = np.eye(4)
        peg[2,3] = .19704
        self.assertAlmostEqual(self.model.floor_gap_mm(peg,.197), .04)
        a = .01
        peg[:3,:3] = [[np.cos(a),0,np.sin(a)],[0,1,0],[-np.sin(a),0,np.cos(a)]]
        self.assertAlmostEqual(self.model.floor_gap_mm(peg,.197), .04-1.99*np.sin(a))
