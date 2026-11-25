"""Check nominal square-peg pickup and KZ poses in the composed stage, with bounded joint travel."""
import itertools
import json
import sys
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'isaacsim_tools'))
from micromani_lerobot_schema import STAGE_PATH


from micromani_square_reach import pickup


def main(out):
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(STAGE_PATH)
    cache = UsdGeom.XformCache()
    def matrix(path):
        return np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(path))).T
    base = matrix('/micromanipulator/base_link')
    rows = []
    for level, slot in itertools.product(range(1, 4), repeat=2):
        path = f'/World/TableParts/peg_L{level}_{slot}'
        pose = matrix(path)
        yaw = np.degrees(np.arctan2(pose[1, 0], pose[0, 0]))
        site = np.array([*pose[:2, 3], .2005])
        exact = pickup(base, site, yaw, 'left', False)
        solved = exact or pickup(base, site, yaw, 'left', True)
        rows.append(dict(peg=path, original_site_m=site.tolist(), centered_vertical_reachable=bool(exact), solution=solved))
    kz = {side:pickup(base, np.array([.008, -.1, .2005]), 0., side, False) for side in ('left','right')}
    passed = all(r['solution'] and r['solution']['fk_residual_um'] < 1 for r in rows) and all(kz.values())
    out.write_text(json.dumps(dict(pickups=rows, assembly_seat=kz, nominal_kinematic_pass=bool(passed)),indent=2))
    return passed


if __name__ == '__main__':
    sys.exit(0 if main(Path(sys.argv[1])) else 1)
