import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent / 'controller'))
from table_vision import wlt_pocket_candidates

class TestWLTPockets(unittest.TestCase):
    def test_matching_parts_and_other_pockets(self):
        centers = [(None, (x, y, .198)) for x,y in [
            (-.0505, -.079), (-.0375, -.079), (-.0245, -.079), (.0115, -.115), (.0245, -.078)]]
        self.assertEqual(wlt_pocket_candidates({'gold': centers, 'sleeve': centers}),
                         {'gold': [centers[1]], 'sleeve': [centers[3]]})

    def test_empty_observation_stays_empty(self):
        self.assertEqual(wlt_pocket_candidates({'gold': [], 'sleeve': []}), {'gold': [], 'sleeve': []})
