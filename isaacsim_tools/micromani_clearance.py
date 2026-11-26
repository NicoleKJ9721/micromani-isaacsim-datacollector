"""Preflight synchronized joint segments against the platform's CAD surfaces."""
from itertools import combinations
import numpy as np
import warp as wp
from micromani_home_geometry import meshes, xml
from micromani_robot_calibration import frames

@wp.kernel
def _intersections(source: wp.uint64, other: wp.uint64, transforms: wp.array(dtype=wp.mat44),
                   hits: wp.array(dtype=wp.int32)):
    sample, face = wp.tid()
    m = transforms[sample]
    a = wp.transform_point(m, wp.mesh_get_point(source, wp.mesh_get_index(source, 3*face)))
    b = wp.transform_point(m, wp.mesh_get_point(source, wp.mesh_get_index(source, 3*face+1)))
    c = wp.transform_point(m, wp.mesh_get_point(source, wp.mesh_get_index(source, 3*face+2)))
    query = wp.mesh_query_aabb(other, wp.min(a,wp.min(b,c)), wp.max(a,wp.max(b,c)))
    for j in query:
        p = wp.mesh_get_point(other, wp.mesh_get_index(other, 3*j))
        q = wp.mesh_get_point(other, wp.mesh_get_index(other, 3*j+1))
        r = wp.mesh_get_point(other, wp.mesh_get_index(other, 3*j+2))
        # Warp's triangle predicate uses an absolute epsilon on unnormalized
        # plane equations. Use local millimetres for the micro-scale CAD.
        if wp.intersect_tri_tri(wp.vec3(0.0),(b-a)*1000.0,(c-a)*1000.0,
                                (p-a)*1000.0,(q-a)*1000.0,(r-a)*1000.0) != 0:
            wp.atomic_max(hits, sample, 1)
            break


def stage_triangles(stage, root, local_frame=None, *, enabled_colliders=False):
    from pxr import Usd, UsdGeom, UsdPhysics
    subtree = stage.GetPrimAtPath(root)
    if not subtree:
        raise ValueError(f'missing mesh subtree: {root}')
    cache = UsdGeom.XformCache()
    inverse = np.eye(4) if local_frame is None else np.linalg.inv(
        np.asarray(cache.GetLocalToWorldTransform(stage.GetPrimAtPath(local_frame))).T)
    triangles = []
    for prim in Usd.PrimRange(subtree):
        if prim.IsA(UsdGeom.Mesh):
            if enabled_colliders and (not prim.HasAPI(UsdPhysics.CollisionAPI)
                                      or not UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()):
                continue
            mesh = UsdGeom.Mesh(prim)
            if not np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3):
                raise ValueError(f'expected triangle mesh: {prim.GetPath()}')
            matrix = inverse @ np.asarray(cache.GetLocalToWorldTransform(prim)).T
            vertices = np.asarray(mesh.GetPointsAttr().Get()) @ matrix[:3,:3].T + matrix[:3,3]
            triangles.append(vertices[np.asarray(mesh.GetFaceVertexIndicesAttr().Get())])
    return np.concatenate(triangles)


class PlatformClearance:
    # All axes share the same quintic blend. Sampling its straight joint-space
    # segment includes both endpoints regardless of the selected drive speed.
    spacing = np.tile([.0005,.0005,.0005,np.deg2rad(1),np.deg2rad(1),np.deg2rad(1),.000125], 2)

    @classmethod
    def from_stage(cls, stage):
        bodies = {}
        for name in meshes:
            if name == 'base_link':
                continue
            root = '/micromanipulator/' + name
            bodies[name] = stage_triangles(stage, root + '/visuals', root)
        if stage.GetPrimAtPath('/World/OperationTable'):
            bodies['table'] = stage_triangles(stage, '/World/OperationTable')
        return cls(bodies)

    def __init__(self, bodies):
        self.device = wp.get_preferred_device()
        self.models = {}
        self.faces = {}
        self.bounds = {}
        for name, vertices in bodies.items():
            self.models[name] = wp.Mesh(points=wp.array(vertices, dtype=wp.vec3, device=self.device),
                                        indices=wp.array(np.arange(len(vertices)), dtype=wp.int32, device=self.device))
            self.faces[name] = len(vertices)//3
            lo, hi = vertices.min(0), vertices.max(0)
            self.bounds[name] = ((hi+lo)/2,(hi-lo)/2)
        joined = {frozenset((j.find('parent').get('link'), j.find('child').get('link'))) for j in xml.findall('joint')}
        self.pairs = [(a,b) for a,b in combinations(bodies,2) if frozenset((a,b)) not in joined]

    def check(self, start, target):
        start = np.asarray(start)
        delta = np.asarray(target)-start
        steps = max(1, int(np.ceil(np.max(np.abs(delta)/self.spacing))))
        samples = [frames(start+delta*u) for u in np.linspace(0,1,steps+1)]
        transforms = {}
        bounds = {}
        for name, (center, radius) in self.bounds.items():
            m = np.stack([p[name] for p in samples]) if name!='table' else np.broadcast_to(np.eye(4),(steps+1,4,4))
            transforms[name] = m
            centers = m[:,:3,:3] @ center + m[:,:3,3]
            radii = np.abs(m[:,:3,:3]) @ radius
            bounds[name] = (centers-radii,centers+radii)
        first = None
        for a,b in self.pairs:
            lo,hi = bounds[a]
            low,high = bounds[b]
            indices = np.flatnonzero(np.all((lo<=high)&(low<=hi),axis=1))
            if first is not None:
                indices = indices[indices<first[0]]
            if not len(indices):
                continue
            if self.faces[a]>self.faces[b]:
                a,b=b,a
            relative = np.linalg.inv(transforms[b][indices]) @ transforms[a][indices]
            matrices = wp.array(relative,dtype=wp.mat44,device=self.device)
            hits = wp.zeros(len(indices),dtype=wp.int32,device=self.device)
            wp.launch(_intersections,(len(indices),self.faces[a]),inputs=[self.models[a].id,self.models[b].id,matrices,hits],device=self.device)
            found = np.flatnonzero(hits.numpy())
            if len(found):
                first = (int(indices[found[0]]),a,b)
                if first[0]==0:
                    break
        if first is not None:
            index,a,b = first
            raise ValueError(f'CAD collision {a} / {b} at path sample {index}/{steps}')
