"""Partition the existing square-task fingertip colliders without changing their outside CAD surface."""
import json
import sys
from pathlib import Path
import numpy as np
import trimesh
import vtk
from vtk.util.numpy_support import vtk_to_numpy
from pxr import Usd
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'isaacsim_tools'))
from micromani_clearance import stage_triangles
from micromani_grasp_audit import polydata
from micromani_lerobot_schema import STAGE_PATH

def clip(tip,side):
    pl=vtk.vtkPlane();pl.SetOrigin(-4,0,0);pl.SetNormal(side,0,0)
    planes=vtk.vtkPlaneCollection();planes.AddItem(pl)
    cut=vtk.vtkClipClosedSurface();cut.SetInputData(tip);cut.SetClippingPlanes(planes)
    cut.SetTolerance(1e-8);cut.GenerateFacesOn()
    tr=vtk.vtkTriangleFilter();tr.SetInputConnection(cut.GetOutputPort());tr.Update()
    out=tr.GetOutput();xyz=vtk_to_numpy(out.GetPoints().GetData())
    return trimesh.Trimesh(vertices=xyz,faces=vtk_to_numpy(out.GetPolys().GetConnectivityArray()).reshape(-1,3),process=True)

d=Path(sys.argv[1]);d.mkdir(parents=True,exist_ok=False)
stage=Usd.Stage.Open(STAGE_PATH);arrays={};summary={}
for index in (1,2):
    path=f'/micromanipulator/link_finger{index}_left'
    xyz=stage_triangles(stage,path+'/collisions',path)*1000.
    original=trimesh.Trimesh(vertices=xyz,faces=np.arange(len(xyz)).reshape(-1,3),process=True)
    assert original.is_watertight
    surface=polydata(original.vertices,original.faces)
    parts=[clip(surface,+1),clip(surface,-1)]
    volume_error=abs(sum(m.volume for m in parts)-original.volume)
    info={'original_volume_mm3':original.volume,'volume_difference_mm3':volume_error,'pieces':{}}
    for name,part in zip(('tip','shank'),parts):
        tag=f'finger{index}_{name}'
        info['pieces'][name]=dict(watertight=part.is_watertight,volume_mm3=part.volume,
                                  extents_mm=part.extents.tolist(),faces=len(part.faces))
        arrays[tag+'_vertices_m']=np.asarray(part.vertices)*.001
        arrays[tag+'_faces']=np.asarray(part.faces,np.int32)
    summary[str(index)]=info
    print('SPLIT',index,info,flush=True)
    if volume_error>1e-5 or not all(m.is_watertight for m in parts):
        raise ValueError('partition changed the solid')
np.savez_compressed(d/'fingers.npz',**arrays)
(d/'quality.json').write_text(json.dumps(summary,indent=2))
