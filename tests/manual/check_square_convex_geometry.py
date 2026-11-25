"""Compare the nine published square-peg surfaces against their convex hulls, in mm."""
import argparse
import itertools
import json
from pathlib import Path
import sys

import numpy as np
from pxr import Usd
from scipy.spatial import ConvexHull
import trimesh

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'isaacsim_tools'))
from micromani_clearance import stage_triangles
from micromani_lerobot_schema import STAGE_PATH


def measure(triangles):
    vertices,indices=np.unique(triangles,axis=0,return_inverse=True)
    faces=indices.reshape(-1,3)
    mesh=trimesh.Trimesh(vertices=vertices,faces=faces,process=False)
    hull=ConvexHull(vertices)
    plane_distance=np.abs(vertices@hull.equations[:,:3].T+hull.equations[:,3])
    # A flat triangle lies on a supporting plane if all three vertices lie on that same plane.
    surface_error_mm=plane_distance[faces].max(1).min(1).max()
    volume_error=abs(hull.volume-abs(mesh.volume))
    return dict(watertight=bool(mesh.is_watertight),mesh_volume_mm3=float(abs(mesh.volume)),
                hull_volume_mm3=float(hull.volume),volume_difference_mm3=float(volume_error),
                hull_vertices=len(hull.vertices),max_triangle_plane_error_um=float(surface_error_mm*1000),
                equivalent=bool(mesh.is_watertight and surface_error_mm<=1.e-6 and volume_error<1.e-5))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('out',type=Path);args=parser.parse_args()
    stage=Usd.Stage.Open(STAGE_PATH)
    rows={}
    for level,slot in itertools.product((1,2,3),repeat=2):
        p=f'/World/TableParts/peg_L{level}_{slot}'
        rows[p]=measure(stage_triangles(stage,p+'/Mesh',p)*1000)
    args.out.write_text(json.dumps(rows,indent=2))
    raise SystemExit(0 if all(r['equivalent'] for r in rows.values()) else 1)
