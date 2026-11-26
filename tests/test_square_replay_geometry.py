import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))
try:
    from pxr import Gf, Usd, UsdGeom
    from scipy.spatial.transform import Rotation
except ImportError:
    Usd = None


@unittest.skipIf(Usd is None,'OpenUSD is required')
class SquareReplayGeometryTests(unittest.TestCase):
    def test_small_measured_rotation_survives_usd_replay_with_a_translated_parent(self):
        from micromani_square_render_replay import SquarePoseReplay
        stage=Usd.Stage.CreateInMemory()
        parent=UsdGeom.Xform.Define(stage,'/Robot')
        parent.AddTranslateOp().Set((.1,.2,-.3))
        wrist=UsdGeom.Xform.Define(stage,'/Robot/Wrist')
        wrist.AddTranslateOp().Set((0.,0.,0.))
        wrist.AddOrientOp().Set(Gf.Quatf(1))
        camera=UsdGeom.Camera.Define(stage,'/Robot/Wrist/Camera')
        UsdGeom.Xformable(camera).AddTranslateOp().Set((0.,.05,0.))
        original=stage.GetRootLayer().ExportToString()
        stage.SetEditTarget(stage.GetSessionLayer())
        replay=SquarePoseReplay(stage,['/Robot/Wrist'])
        for angle in (.021,-.033):
            r=Rotation.from_euler('x',angle,degrees=True)
            xyz=np.array([.08,.13,.21])
            replay.apply([np.r_[xyz,r.as_quat().astype(np.float32)]])
            cache=UsdGeom.XformCache()
            m=np.array(cache.GetLocalToWorldTransform(wrist.GetPrim())).T
            np.testing.assert_allclose(m[:3,3],xyz,atol=1e-12)
            self.assertLess(np.degrees((r.inv()*Rotation.from_matrix(m[:3,:3])).magnitude()),1e-6)
            c=np.array(cache.GetLocalToWorldTransform(camera.GetPrim())).T
            np.testing.assert_allclose(c[:3,3],xyz+r.apply([0.,.05,0.]),atol=1e-10)
        self.assertEqual(original,stage.GetRootLayer().ExportToString())
