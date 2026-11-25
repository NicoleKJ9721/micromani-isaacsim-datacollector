import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_randomization import square_plan_entry


class SquarePlanTests(unittest.TestCase):
    def test_pick_uses_matching_pocket_and_seed(self):
        row = dict(task='T3', tier=2, pocket='F2-3',seed=30001, retry_pick=True,
                   retry_insert=False,correction_demo=False)
        self.assertEqual(square_plan_entry([row],30001,2,3),row)
        for rows,seed,slot in (([row],30001,2),([],30001,3),([row,row],30001,3)):
            with self.assertRaises(ValueError):
                square_plan_entry(rows,seed,2,slot)
