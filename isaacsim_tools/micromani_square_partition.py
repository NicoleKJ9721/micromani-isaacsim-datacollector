"""Session-only collision shapes for the two model-left fingertips used to pick square stock."""
from pathlib import Path
import numpy as np

ASSET = Path(__file__).parent/'assets/square_left_finger_partitions.npz'


def author_partition(stage, originals):
    from pxr import UsdGeom, UsdPhysics, UsdShade, Vt
    if stage.GetEditTarget().GetLayer() != stage.GetSessionLayer():
        raise ValueError('finger partitions belong in the session layer')
    paths = []
    with np.load(ASSET) as arrays:
        for i, source_path in enumerate(originals, 1):
            source = stage.GetPrimAtPath(source_path)
            body = f'/micromanipulator/link_finger{i}_left'
            if not source_path.startswith(body+'/collisions/'):
                raise ValueError(f'unexpected source finger: {source_path}')
            material, _ = UsdShade.MaterialBindingAPI(source).ComputeBoundMaterial('physics')
            source.GetAttribute('physics:collisionEnabled').Set(False)
            for section in ('tip','shank'):
                path = f'{body}/SquareContactGeometry/{section}'
                mesh = UsdGeom.Mesh.Define(stage,path)
                name = f'finger{i}_{section}'
                vertices = np.ascontiguousarray(arrays[name+'_vertices_m'],dtype=np.float32)
                faces = np.ascontiguousarray(arrays[name+'_faces'],dtype=np.int32)
                mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices))
                mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(faces.ravel()))
                mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(faces),3,np.int32)))
                mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.array([vertices.min(0),vertices.max(0)])))
                mesh.CreateSubdivisionSchemeAttr('none')
                mesh.MakeInvisible()
                prim = mesh.GetPrim()
                UsdPhysics.CollisionAPI.Apply(prim).CreateCollisionEnabledAttr(True)
                UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('sdf')
                prim.AddAppliedSchema('PhysxCollisionAPI')
                prim.AddAppliedSchema('PhysxSDFMeshCollisionAPI')
                for key in ('physxCollision:restOffset','physxCollision:contactOffset',
                            'physxSDFMeshCollision:sdfNarrowBandThickness','physxSDFMeshCollision:sdfResolution',
                            'physxSDFMeshCollision:sdfSubgridResolution'):
                    attr = source.GetAttribute(key)
                    prim.CreateAttribute(key,attr.GetTypeName(),custom=False).Set(attr.Get())
                if material:
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material,materialPurpose='physics')
                paths.append(path)
    return paths


def live_shape_hits(stage, paths):
    from isaacsim.core.prims import RigidPrim
    from omni.physx import get_physx_scene_query_interface
    from pxr import UsdGeom
    from scipy.spatial.transform import Rotation
    query = get_physx_scene_query_interface()
    results = {}
    for path in paths:
        body = path.split('/SquareContactGeometry/')[0]
        view = RigidPrim(body,reset_xform_properties=False,prepare_contact_sensors=False)
        view.initialize()
        position, quaternion = view.get_world_poses()
        rotation = Rotation.from_quat(quaternion[0][[1,2,3,0]]).as_matrix()
        mesh = UsdGeom.Mesh(stage.GetPrimAtPath(path))
        vertices = np.asarray(mesh.GetPointsAttr().Get()) @ rotation.T + position[0]
        faces = vertices[np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)]
        normals = np.cross(faces[:,1]-faces[:,0],faces[:,2]-faces[:,0])
        areas = np.linalg.norm(normals,axis=1)
        observed = set()
        def hit(result):
            observed.add(str(result.collision))
            return True
        for index in np.argsort(areas)[-16:][::-1]:
            normal = normals[index]/areas[index]
            origin = faces[index].mean(axis=0) + .0025*normal
            query.raycast_all(origin.tolist(),(-normal).tolist(),.005,hit,True)
            if path in observed:
                break
        results[path] = dict(found=path in observed,hits=sorted(observed))
    return results
