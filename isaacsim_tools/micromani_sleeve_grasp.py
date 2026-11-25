"""Raw two-finger measurements for the microscope sleeve-grasp check."""
import numpy as np


def contacts():
    from omni.physx import get_physx_simulation_interface
    from pxr import PhysicsSchemaTools
    headers, data = get_physx_simulation_interface().get_contact_report()
    sleeve = '/World/TableParts/sleeve_1'
    fingers = {f'/micromanipulator/link_finger{i}_right': i - 1 for i in (1, 2)}
    result = [dict(force=0., normals=[], xyz=[], collider=[]) for _ in range(2)]
    for header in headers:
        actors = [str(PhysicsSchemaTools.intToSdfPath(actor)) for actor in (header.actor0, header.actor1)]
        if sleeve not in actors:
            continue
        sleeve_index = actors.index(sleeve)
        other = actors[1 - sleeve_index]
        if other not in fingers:
            continue
        row = result[fingers[other]]
        collider_id = (header.collider0, header.collider1)[sleeve_index]
        collider = str(PhysicsSchemaTools.intToSdfPath(collider_id))
        start = header.contact_data_offset
        for contact in data[start:start + header.num_contact_data]:
            force = float(np.linalg.norm(contact.impulse)) * 1920
            if force > 0:
                row['force'] += force
                row['normals'].append(list(contact.normal))
                row['xyz'].append(list(contact.position))
                row['collider'].append(collider)
    return result


def snapshot(stage, out):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    from isaacsim.core.prims import RigidPrim

    data = {}
    cache = UsdGeom.XformCache()
    bodies = {'sleeve': '/World/TableParts/sleeve_1',
              **{f'finger{i}': f'/micromanipulator/link_finger{i}_right' for i in (1, 2)}}
    for key, path in bodies.items():
        prim = stage.GetPrimAtPath(path)
        view = RigidPrim(path, reset_xform_properties=False, prepare_contact_sensors=False)
        view.initialize()
        position, rotation = view.get_world_poses()
        quat = Gf.Quatd(float(rotation[0, 0]), Gf.Vec3d(*map(float, rotation[0, 1:])))
        pose = Gf.Matrix4d().SetRotate(quat)
        pose.SetTranslateOnly(Gf.Vec3d(*map(float, position[0])))
        data[key + '_pose'] = np.asarray(pose)
        for child in Usd.PrimRange(prim):
            if not child.IsA(UsdGeom.Mesh):
                continue
            name = key if key == 'sleeve' else key + ('_collision' if child.HasAPI(UsdPhysics.CollisionAPI) else '_visual')
            if key == 'sleeve' and child.GetName() in ('Flange', 'Barrel'):
                name = 'sleeve_' + child.GetName()
            if name in data:
                raise ValueError(f'multiple meshes at {path}: {name}')
            geom = UsdGeom.Mesh(child)
            transform = np.asarray(cache.GetLocalToWorldTransform(child) *
                                   cache.GetLocalToWorldTransform(prim).GetInverse() * pose)
            vertices = np.asarray(geom.GetPointsAttr().Get())
            data[name] = (vertices @ transform[:3, :3] + transform[3, :3]) * 1000
            if not np.all(np.asarray(geom.GetFaceVertexCountsAttr().Get()) == 3):
                raise ValueError(f'expected a triangle mesh at {child.GetPath()}')
            data[name + '_faces'] = np.asarray(geom.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    np.savez_compressed(out / 'geometry.npz', **data)

def clip(points, axis, boundary, direction):
    if not len(points):
        return []
    result = []
    for (a, b) in zip(points, [*points[1:], points[0]]):
        (va, vb) = (direction * (a[axis] - boundary), direction * (b[axis] - boundary))
        if va >= 0:
            result.append(a)
        if (va >= 0) != (vb >= 0):
            result.append(a + va / (va - vb) * (b - a))
    return result

def split_sleeve_collision(stage):
    """Separate the flange and barrel contact manifolds without changing their exterior."""
    from pxr import Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, Vt
    sleeve = stage.GetPrimAtPath('/World/TableParts/sleeve_1')
    (original,) = [p for p in Usd.PrimRange(sleeve) if p.HasAPI(UsdPhysics.CollisionAPI)]
    mesh = UsdGeom.Mesh(original)
    material, _ = UsdShade.MaterialBindingAPI(original).ComputeBoundMaterial('physics')
    if not material:
        raise ValueError('sleeve collision mesh lacks its physics material')
    cache = UsdGeom.XformCache()
    m = np.asarray(cache.GetLocalToWorldTransform(original) * cache.GetLocalToWorldTransform(sleeve).GetInverse())
    vertices = (np.asarray(mesh.GetPointsAttr().Get()) @ m[:3, :3] + m[3, :3]) * 1000
    from scipy.spatial import Delaunay, ConvexHull
    faces_orig = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
    # Place the internal boundary 0.25 microns beyond the flat shoulder.
    cut = 0.50025
    for (name, side) in [('Flange', -1), ('Barrel', 1)]:
        tris = []
        for face in faces_orig:
            poly = clip(list(vertices[face]), 2, cut, side)
            for j in range(1, len(poly) - 1):
                tris.append([poly[0], poly[j], poly[j + 1]])
        (xyz, idx) = np.unique(np.round(np.reshape(tris, (-1, 3)), 8), axis=0, return_inverse=True)
        faces = idx.reshape(-1, 3).tolist()
        rim = np.flatnonzero(abs(xyz[:, 2] - cut) < 1e-08)
        xy = xyz[rim, :2]
        radius = np.linalg.norm(xy, axis=1)
        inner = xy[radius < (radius.max() + radius.min()) / 2]
        eq = ConvexHull(inner).equations
        for t in Delaunay(xy).simplices:
            center = xy[t].mean(0)
            if (eq[:, :2] @ center + eq[:, 2]).max() <= 1e-08:
                continue
            if side > 0:
                t = t[::-1]
            faces.append(rim[t].tolist())
        v = xyz * 0.001
        col = UsdGeom.Mesh.Define(stage, sleeve.GetPath().AppendChild(name))
        col.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v.astype(np.float32)))
        col.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(faces, np.int32).ravel()))
        col.CreateFaceVertexCountsAttr([3] * len(faces))
        col.CreateVisibilityAttr('invisible')
        p = col.GetPrim()
        UsdShade.MaterialBindingAPI.Apply(p).Bind(material, materialPurpose='physics')
        UsdPhysics.CollisionAPI.Apply(p)
        UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr('sdf')
        PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(p).CreateSdfResolutionAttr(1024)
        c = PhysxSchema.PhysxCollisionAPI.Apply(p)
        c.CreateContactOffsetAttr(5e-06)
        c.CreateRestOffsetAttr(1e-06)
    UsdPhysics.CollisionAPI(original).CreateCollisionEnabledAttr(False)
