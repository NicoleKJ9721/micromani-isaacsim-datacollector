import sys
import unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
from micromani_square_quality import configure_square_finger_contacts
from micromani_lerobot_schema import STAGE_PATH


class SquareContactOffsetsTests(unittest.TestCase):
    def test_offsets_only_on_two_active_finger_meshes_in_session(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        stage=Usd.Stage.Open(STAGE_PATH)
        stage.SetEditTarget(stage.GetSessionLayer())
        peg=stage.GetPrimAtPath('/World/TableParts/peg_L2_3/Mesh')
        peg_before=peg.GetAttribute('physxCollision:restOffset').Get()
        paths=configure_square_finger_contacts(stage)
        self.assertEqual(len(paths),2)
        self.assertEqual(peg.GetAttribute('physxCollision:restOffset').Get(),peg_before)
        for path in paths:
            prim=stage.GetPrimAtPath(path)
            self.assertAlmostEqual(prim.GetAttribute('physxCollision:restOffset').Get()*1e6,1.5,places=5)
            self.assertAlmostEqual(prim.GetAttribute('physxCollision:contactOffset').Get()*1e6,3.,places=5)
        configure_square_finger_contacts(stage,rest_um=5.,contact_um=7.)
        for path in paths:
            prim=stage.GetPrimAtPath(path)
            self.assertAlmostEqual(prim.GetAttribute('physxCollision:restOffset').Get()*1e6,5.,places=5)
            self.assertAlmostEqual(prim.GetAttribute('physxCollision:contactOffset').Get()*1e6,7.,places=5)


    def test_only_unhandled_tray_bodies_with_disabled_sleep_get_a_threshold(self):
        try:
            from pxr import Usd, UsdPhysics
        except ImportError:
            self.skipTest('requires OpenUSD')
        from micromani_square_quality import allow_idle_stock_sleep
        stage = Usd.Stage.Open(STAGE_PATH)
        stage.SetEditTarget(stage.GetSessionLayer())
        parts = [prim for prim in stage.GetPrimAtPath('/World/TableParts').GetChildren()
                 if prim.HasAPI(UsdPhysics.RigidBodyAPI)]
        paths = [str(prim.GetPath()) for prim in parts]
        peg = '/World/TableParts/peg_L3_2'
        block = '/World/TableParts/block_1'
        custom = '/World/TableParts/peg_L1_1'
        attrs = {path: stage.GetPrimAtPath(path).GetAttribute('physxRigidBody:sleepThreshold')
                 for path in paths}
        attrs[custom].Set(2e-5)
        before = {path: attr.Get() for path, attr in attrs.items()}
        self.assertEqual(before[peg], 0.)
        self.assertEqual(before[block], 0.)
        report = allow_idle_stock_sleep(stage, paths, peg, block)
        changed = set(paths) - {peg, block, custom}
        self.assertEqual(set(report['parts']), changed)
        for path, attr in attrs.items():
            self.assertAlmostEqual(attr.Get(), 5e-5 if path in changed else before[path], places=10)
        self.assertFalse(stage.GetRootLayer().dirty)

    def test_kz_support_offsets_are_applied_to_the_session_only(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        from micromani_square_bore_mesh import PLATE, configure_square_seat_contacts
        stage=Usd.Stage.Open(STAGE_PATH)
        stage.SetEditTarget(stage.GetSessionLayer())
        floor=stage.GetPrimAtPath(PLATE)
        holder=stage.GetPrimAtPath('/World/TableParts/block_1/Mesh')
        peg=stage.GetPrimAtPath('/World/TableParts/peg_L2_2/Mesh')
        before=peg.GetAttribute('physxCollision:restOffset').Get()
        configure_square_seat_contacts(stage)
        for prim,rest,contact in ((floor,3.,10.),(holder,2.,4.)):
            for key,want in (('restOffset',rest),('contactOffset',contact)):
                self.assertAlmostEqual(prim.GetAttribute('physxCollision:'+key).Get()*1e6,want,places=5)
        self.assertEqual(peg.GetAttribute('physxCollision:restOffset').Get(),before)
        self.assertFalse(stage.GetRootLayer().dirty)

    def test_operator_left_uses_only_the_right_model_fingers(self):
        try:
            from pxr import Usd
        except ImportError:
            self.skipTest('requires OpenUSD')
        stage=Usd.Stage.Open(STAGE_PATH)
        stage.SetEditTarget(stage.GetSessionLayer())
        left=configure_square_finger_contacts(stage,rest_um=1.,contact_um=3.)
        right=configure_square_finger_contacts(stage,rest_um=5.,contact_um=7.,side='right')
        self.assertEqual(len(right),2)
        self.assertTrue(all('_right/' in path for path in right))
        for path in left:
            self.assertAlmostEqual(stage.GetPrimAtPath(path).GetAttribute('physxCollision:restOffset').Get()*1e6,1.)
        self.assertFalse(stage.GetRootLayer().dirty)
