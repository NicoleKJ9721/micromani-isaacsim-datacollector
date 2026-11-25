"""Certify separation of the square-task robot CAD and the finite microscope housing envelope."""
import argparse
import json
from pathlib import Path

import numpy as np


def cylinder_box_separation(center, half, middle, axis, radius, half_length):
    """Largest separating projection tested. A positive result lower-bounds surface distance."""
    offset = center-middle
    radial = offset - axis*np.dot(offset,axis)
    directions = np.vstack([np.eye(3), axis, np.cross(np.eye(3),axis), radial, offset])
    norms = np.linalg.norm(directions,axis=1)
    directions = directions[norms>1e-12]/norms[norms>1e-12,None]
    axial = np.clip(directions@axis,-1.,1.)
    cylinder = half_length*np.abs(axial) + radius*np.sqrt(1.-axial**2)
    return float((np.abs(directions@offset) - np.abs(directions)@half - cylinder).max())


class LinkMeshBounds:
    def __init__(self, triangles):
        self.triangles = np.asarray(triangles).reshape(-1,3,3)
        lo = self.triangles.min(axis=(0,1))
        hi = self.triangles.max(axis=(0,1))
        self.center, self.half = (hi+lo)/2, (hi-lo)/2
        self.children = None

    def lower_bound(self, middle, axis, radius, half_length):
        gap = cylinder_box_separation(self.center,self.half,middle,axis,radius,half_length)
        if gap > 0. or len(self.triangles)==1:
            return gap
        if self.children is None:
            centroids = self.triangles.mean(axis=1)
            order = centroids[:,np.ptp(centroids,axis=0).argmax()].argsort()
            first, second = np.array_split(order,2)
            self.children = [LinkMeshBounds(self.triangles[ix]) for ix in (first,second)]
        return min(child.lower_bound(middle,axis,radius,half_length) for child in self.children)


def audit(raw, output):
    from pxr import Usd,UsdGeom
    from micromani_clearance import stage_triangles
    from micromani_lerobot_schema import STAGE_PATH
    from micromani_microscope import geometry
    from micromani_robot_calibration import frames

    entry = json.loads((raw/'session.json').read_text())['episodes'][0]
    camera = geometry(entry['dataContract']['microscope']['config'])['microscope']
    eye = np.array(camera['eye'])
    axis = eye-camera['target']
    axis /= np.linalg.norm(axis)
    radius, length = .025, .250
    middle = eye + axis*length/2
    stage = Usd.Stage.Open(STAGE_PATH)
    root = '/micromanipulator/'
    base = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath(root+'base_link'))).T
    models = {}
    for link in frames([0.]*14):
        path = root+link
        models[link] = LinkMeshBounds(stage_triangles(stage,path+'/visuals',path))

    rows=[]
    with (raw/entry['directory']/'frames.jsonl').open() as stream:
        for lineno,line in enumerate(stream):
            row=json.loads(line)
            if row['frame_index']!=lineno:
                raise ValueError(f'discontinuous capture at {lineno}')
            readings={}
            for link,link_pose in frames(row['measured_state']).items():
                pose=base@link_pose
                inverse=pose[:3,:3].T
                readings[link]=1000*models[link].lower_bound(inverse@(middle-pose[:3,3]),inverse@axis,radius,length/2)
            worst=min(readings,key=readings.get)
            rows.append(dict(frame=lineno,link=worst,lower_bound_mm=readings[worst]))
    if len(rows)!=entry['frames']:
        raise ValueError('missing measured frames')
    unresolved=[r['frame'] for r in rows if r['lower_bound_mm']<=0]
    result=dict(checked_frames=len(rows),checked_links=list(models),sample_hz=30,radius_mm=radius*1000,
                length_mm=length*1000,unresolved_frames=unresolved,worst=min(rows,key=lambda r:r['lower_bound_mm']),
                housing='nominal finite cylinder',source=str(raw.resolve()),per_frame=rows)
    output.write_text(json.dumps(result,indent=2))
    print(result['worst'],'frames',len(rows),'unresolved',len(unresolved),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw',type=Path)
    parser.add_argument('out',type=Path)
    args=parser.parse_args()
    audit(args.raw,args.out)
