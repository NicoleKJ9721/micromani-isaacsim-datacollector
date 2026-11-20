import unittest
from sync_metrics import measure_overlap
class TestSync(unittest.TestCase):
    def samples(self,delayed):
        q=[0.]*14;rows=[]
        for phase,ids in [('Parallel descent',(2,9)),('Parallel clamp',(6,13)),('Parallel lift',(2,9)),('Turn both horizontal',(5,12))]:
            for i in range(24):
                if i<12:q[ids[0]]+=.001
                if (i>=12 if delayed else i<12):q[ids[1]]+=.001
                rows.append(dict(joints=q.copy(),phase=phase))
        return rows
    def test_measured_concurrent_motion(self):self.assertEqual(len(measure_overlap(self.samples(False))),4)
    def test_rejects_sequential_motion_under_shared_label(self):
        with self.assertRaises(AssertionError):measure_overlap(self.samples(True))
