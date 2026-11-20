import unittest
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_lerobot_schema import DEFAULT_HOME_ACTION,CONTROL_ORDER,JOINT_LIMITS
from micromani_motion import JointMotion

class MotionRangeTests(unittest.TestCase):
    def test_rejection_does_not_change_active_drive_reference(self):
        class Blocked:
            def check(self,start,target):
                raise ValueError('CAD collision')
        m = JointMotion(DEFAULT_HOME_ACTION,Blocked())
        with self.assertRaisesRegex(ValueError,'CAD collision'):
            m.submit([0.]*14)
        self.assertEqual(m.reference,list(DEFAULT_HOME_ACTION))
        self.assertEqual(m.target,list(DEFAULT_HOME_ACTION))
        self.assertEqual(m.status,'idle')

    def test_full_stroke_synchronized_peak_rates_for_both_arms(self):
        lo,hi=zip(*(JOINT_LIMITS[name] for name in CONTROL_ORDER))
        m=JointMotion(lo)
        m.submit(hi)
        for start,end,v,a in zip(lo,hi,m.velocity,m.acceleration):
            self.assertLessEqual(1.875*(end-start)/m.duration,v+1e-12)
            self.assertLessEqual((10/(3**.5))*(end-start)/m.duration**2,a+1e-12)

    def test_all_urdf_velocities_match_working_speeds_in_si(self):
        import xml.etree.ElementTree as ET
        from micromani_lerobot_schema import GRIPPER_MAP
        urdf = Path(__file__).resolve().parents[1]/'urdf/微纳机器人URDF.urdf'
        joints = {j.get('name'): j for j in ET.parse(urdf).getroot().findall('joint')}
        for name, speed in zip(CONTROL_ORDER, JointMotion.velocity):
            for raw in GRIPPER_MAP.get(name, (name,)):
                self.assertAlmostEqual(float(joints[raw].find('limit').get('velocity')), speed)

    def test_catalog_speeds_and_26mm_symmetric_stroke(self):
        from micromani_lerobot_schema import GRIPPER_MAP
        import xml.etree.ElementTree as ET
        urdf = ET.parse(Path(__file__).resolve().parents[1] / 'urdf/微纳机器人URDF.urdf')
        for offset, side in ((0, 'left'), (7, 'right')):
            self.assertEqual(JointMotion.velocity[offset:offset + 3], [.030] * 3)
            self.assertEqual(JointMotion.velocity[offset + 6], .052)
            name = side + '_gripper'
            self.assertEqual(JOINT_LIMITS[name], (0., .013))
            for finger in GRIPPER_MAP[name]:
                limit = urdf.find(f".//joint[@name='{finger}']/limit")
                self.assertAlmostEqual(float(limit.get('upper')), .013)
