import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_randomization import operator_style


class SquareStyleTests(unittest.TestCase):
    def test_seeded_choices_stay_inside_operator_ranges(self):
        first = operator_style(30001)
        self.assertEqual(first, operator_style(30001))
        self.assertNotEqual(first, operator_style(30002))
        styles = [operator_style(i) for i in range(30000,30200)]
        self.assertTrue(any(s['micro_adjustments'] for s in styles))
        self.assertTrue(any(not s['pauses_s'] for s in styles))
        for s in styles:
            self.assertLessEqual(len(s['pauses_s']),4)
            self.assertLessEqual(len(s['micro_adjustments']),2)
            for sec in s['pauses_s'].values():
                self.assertTrue(.3 <= sec <= 1.5)
            for action in s['micro_adjustments'].values():
                self.assertTrue(20 <= abs(action['dy_um']) <= 100)
                self.assertTrue(.5 <= action['duration_s'] <= 1.)
            self.assertLessEqual(max(map(abs,s['carry_midpoint_offset_mm'])),1.)
