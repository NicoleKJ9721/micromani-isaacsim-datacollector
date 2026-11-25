import sys
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_scope_gap import cylinder_box_separation, LinkMeshBounds


class ScopeGapTests(unittest.TestCase):
    def test_end_side_and_contact(self):
        middle=np.array([0.,0.,5.]); axis=np.array([0.,0.,1.])
        half=np.array([1.,1.,1.])
        def gap(center):
            return cylinder_box_separation(np.array(center),half,middle,axis,2.,5.)
        self.assertAlmostEqual(gap([4.,0.,5.]),1.)
        self.assertAlmostEqual(gap([0.,0.,13.]),2.)
        self.assertLessEqual(gap([3.,0.,5.]),0.)
        self.assertLess(gap([0.,0.,5.]),0.)

    def test_triangle_clusters_surrounding_the_scope(self):
        left=np.array([[-4.,0.,5.],[-4.,1.,5.],[-4.,0.,6.]])
        right=left.copy(); right[:,0]=4.
        model=LinkMeshBounds(np.stack([left,right]))
        kwargs=(np.array([0.,0.,5.]),np.array([0.,0.,1.]),2.,5.)
        self.assertAlmostEqual(model.lower_bound(*kwargs),2.)
        crossing=LinkMeshBounds(np.stack([left*np.array([-1,1,1]),[[0,0,5],[0,1,5],[0,0,6]]]))
        self.assertLessEqual(crossing.lower_bound(*kwargs),0.)
