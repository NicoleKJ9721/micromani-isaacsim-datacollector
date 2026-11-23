"""Check the composed assembly using Isaac Sim's USD Python environment."""
from pathlib import Path
from pxr import Usd, UsdGeom

import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'isaacsim_tools'))
from micromani_lerobot_schema import STAGE_PATH
scene = Path(STAGE_PATH)
def check(stage):
    for side in ('left', 'right'):
        arm = '/micromanipulator/link6_' + side
        camera = stage.GetPrimAtPath(f'{arm}/{side}_wrist_camera')
        assert camera.IsA(UsdGeom.Camera) and camera.IsActive(), camera
        assert UsdGeom.Imageable(camera).ComputeVisibility() != 'invisible', camera
        housing = camera.GetChild('ExternalHousing')
        for name in ('Case', 'LensBarrel', 'FrontElement', 'Adapter'):
            part = housing.GetChild(name)
            assert part and UsdGeom.Imageable(part).ComputeVisibility() == 'invisible', str(part)
        visuals = stage.GetPrimAtPath(arm + '/visuals')
        assert any(p.IsA(UsdGeom.Mesh) and UsdGeom.Imageable(p).ComputeVisibility() != 'invisible'
                   for p in Usd.PrimRange(visuals, Usd.TraverseInstanceProxies())), arm
    global_case = stage.GetPrimAtPath('/World/global_camera/ExternalHousing/Case')
    assert global_case and UsdGeom.Imageable(global_case).ComputeVisibility() != 'invisible'
if __name__ == '__main__':
    check(Usd.Stage.Open(str(scene)))
    print('PASS: both wrist covers hidden, both CAD visuals and cameras active, global cover visible')
