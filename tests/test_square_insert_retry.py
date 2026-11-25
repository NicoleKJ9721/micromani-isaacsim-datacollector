import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_motion import InsertionMonitor


class SquareRetryTests(unittest.TestCase):
    def test_force_event_stops_at_threshold(self):
        guard=InsertionMonitor(0.,3.)
        self.assertEqual(guard.observe(.1,2.99,.5),'force_limit')
        self.assertIsNone(guard.observe(.1,2.99,.499))

    def test_stall_requires_a_full_second_and_real_remaining_travel(self):
        guard=InsertionMonitor(0.,3.)
        self.assertIsNone(guard.observe(.98,2.9998,.01))
        self.assertEqual(guard.observe(1.01,2.9997,.01),'stalled')
        guard=InsertionMonitor(0.,.05)
        self.assertIsNone(guard.observe(1.02,.05,.01))
        guard=InsertionMonitor(0.,3.)
        self.assertIsNone(guard.observe(1.01,2.83,.01))
        self.assertIsNone(guard.observe(1.8,2.83,.01))
        self.assertEqual(guard.observe(2.02,2.83,.01),'stalled')
