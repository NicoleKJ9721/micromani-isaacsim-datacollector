import sys
import unittest
from pathlib import Path

import numpy as np
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'isaacsim_tools'))


class SquarePartitionTests(unittest.TestCase):
    def test_authors_four_separate_shapes_without_editing_the_source_layer(self):
        try:
            from pxr import Usd, UsdPhysics
        except ImportError:
            self.skipTest('requires OpenUSD')
        from micromani_lerobot_schema import STAGE_PATH
        from micromani_square_quality import configure_square_finger_contacts
        from micromani_square_partition import author_partition, ASSET
        stage=Usd.Stage.Open(STAGE_PATH)
        stage.SetEditTarget(stage.GetSessionLayer())
        original=configure_square_finger_contacts(stage,5.,7.)
        paths=author_partition(stage,original)
        self.assertEqual(len(set(paths)),4)
        with np.load(ASSET) as mesh:
            for i,path in enumerate(paths):
                finger=i//2+1;section=path.rsplit('/',1)[-1]
                source=stage.GetPrimAtPath(original[i//2]);prim=stage.GetPrimAtPath(path)
                self.assertFalse(source.GetAttribute('physics:collisionEnabled').Get())
                self.assertTrue(UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get())
                self.assertEqual(prim.GetAttribute('physics:approximation').Get(),'sdf')
                for key in ('physxSDFMeshCollision:sdfResolution','physxCollision:restOffset','physxCollision:contactOffset'):
                    self.assertEqual(prim.GetAttribute(key).Get(),source.GetAttribute(key).Get())
                vertices=np.array(prim.GetAttribute('points').Get())
                np.testing.assert_array_equal(vertices,mesh[f'finger{finger}_{section}_vertices_m'].astype(np.float32))
        self.assertFalse(stage.GetRootLayer().dirty)
