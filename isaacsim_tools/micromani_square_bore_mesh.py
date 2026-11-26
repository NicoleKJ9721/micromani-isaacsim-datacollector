"""Signed clearance of the published convex square pin inside the straight extruded bore."""
import numpy as np


class SquareBoreMesh:
    def __init__(self, pin_triangles_mm, block_triangles_mm):
        pin = np.asarray(pin_triangles_mm).reshape(-1, 3, 3)
        block = np.asarray(block_triangles_mm).reshape(-1, 3, 3)
        self.vertices, indices = np.unique(pin.reshape(-1, 3), axis=0, return_inverse=True)
        faces = indices.reshape(-1, 3)
        edges = np.concatenate([faces[:,[0,1]], faces[:,[1,2]], faces[:,[2,0]]])
        self.edges = np.unique(np.sort(edges, axis=1), axis=0)
        normals = np.cross(block[:,1]-block[:,0], block[:,2]-block[:,0])
        length = np.linalg.norm(normals, axis=1)
        # Inner faces of this centred through-bore point toward the bore axis.
        inner = ((length > 0) & (np.abs(normals[:,2]) < 1e-6*length)
                 & (np.einsum('ij,ij->i', normals[:,:2], block.mean(axis=1)[:,:2]) < 0))
        if not np.any(inner):
            raise ValueError('no inward-facing vertical walls on the square bore')
        n = normals[inner,:2] / length[inner,None]
        boundary = np.einsum('ij,ij->i', n, block[inner,0,:2])
        planes = np.column_stack([n,boundary])
        _,first = np.unique(np.round(planes,9), axis=0, return_index=True)
        self.normals = n[first]
        self.boundary = boundary[first]
        self.bottom = block[inner,:,2].min()
        self.top = block[inner,:,2].max()

    @classmethod
    def from_stage(cls, stage, peg_path, block_path):
        from micromani_clearance import stage_triangles
        from scipy.spatial import ConvexHull
        vertices = np.unique(stage_triangles(stage,peg_path+'/Mesh',peg_path)*1000.,axis=0)
        hull = ConvexHull(vertices)
        # The published nine convex pins were checked against their CAD surfaces.
        # Dropping their coplanar subdivision vertices keeps the per-step test small.
        return cls(vertices[hull.simplices],stage_triangles(stage,block_path+'/Mesh',block_path)*1000.)

    def floor_gap_mm(self, peg_pose, support_z_m):
        return float((peg_pose[2,3]-support_z_m)*1000. + (self.vertices @ peg_pose[2,:3]).min())

    def seat_measurement(self, peg_pose, block_pose, support_z_m):
        floor = self.floor_gap_mm(peg_pose, support_z_m)
        wall = self.clearance(peg_pose, block_pose)
        return dict(floor_gap_mm=floor, wall_gap_mm=wall,
                    seated=0. <= floor < .1 and wall is not None and wall >= 0.)

    def clearance(self, peg_pose, block_pose):
        """Return mm to the closest hole face over the depth occupied by the pin."""
        inverse = block_pose[:3,:3].T
        rotation = inverse @ peg_pose[:3,:3]
        offset = inverse @ (peg_pose[:3,3]-block_pose[:3,3]) * 1000.
        vertices = self.vertices @ rotation.T + offset
        z = vertices[:,2]
        if z.min() > self.top or z.max() < self.bottom:
            return None
        points = [vertices[(z >= self.bottom) & (z <= self.top),:2]]
        a,b = vertices[self.edges[:,0]], vertices[self.edges[:,1]]
        for height in (self.bottom,self.top):
            mask = (a[:,2]-height)*(b[:,2]-height) < 0
            start, delta = a[mask], b[mask]-a[mask]
            t = (height-start[:,2])/delta[:,2]
            points.append(start[:,:2]+t[:,None]*delta[:,:2])
        return float((np.concatenate(points) @ self.normals.T - self.boundary).min())


PLATE = '/World/OperationTable/WLT_001_tray_plate'

def configure_square_seat_contacts(stage):
    if stage.GetEditTarget().GetLayer() != stage.GetSessionLayer():
        raise ValueError('square seat contact setup requires the session layer')
    stage.GetPrimAtPath(PLATE).GetAttribute('physxCollision:restOffset').Set(3.e-6)
    holder=stage.GetPrimAtPath('/World/TableParts/block_1/Mesh')
    holder.GetAttribute('physxCollision:restOffset').Set(2.e-6)
    holder.GetAttribute('physxCollision:contactOffset').Set(4.e-6)


def stock_footprint(local, world):
    """Project the pin's machined bottom face, including when the stock is tilted."""
    from scipy.spatial import ConvexHull
    bottom = np.unique(world[local[:, 2] <= local[:, 2].min() + 1e-9, :2], axis=0)
    return bottom[ConvexHull(bottom).vertices]


def stock_floor_height(plate_triangles, footprint, bottom_z):
    """Highest flat upward tray face supporting positive area of the convex stock footprint."""
    faces = np.asarray(plate_triangles).reshape(-1, 3, 3)
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    xy = faces[:, :, :2]
    candidates = ((normals[:, 2] > 0) & (np.ptp(faces[:, :, 2], axis=1) < 1e-9)
                  & (faces[:, 0, 2] <= bottom_z + 1e-10)
                  & (xy.min(axis=1) <= footprint.max(axis=0)).all(axis=1)
                  & (xy.max(axis=1) >= footprint.min(axis=0)).all(axis=1))
    edges = np.roll(footprint, -1, axis=0) - footprint
    heights = []
    for face in faces[candidates]:
        triangle = face[:, :2]
        sides = np.concatenate((edges, np.roll(triangle, -1, axis=0) - triangle))
        axes = np.column_stack((-sides[:, 1], sides[:, 0]))
        a, b = footprint @ axes.T, triangle @ axes.T
        if np.all(np.minimum(a.max(0), b.max(0)) > np.maximum(a.min(0), b.min(0))):
            heights.append(face[0, 2])
    if not heights:
        raise ValueError('no horizontal tray support beneath the square pin')
    return float(max(heights))


def support_height(stage):
    from micromani_clearance import stage_triangles
    triangles=stage_triangles(stage,PLATE).reshape(-1,3,3)
    xy=np.array([.008,-.100])
    near=np.all(np.abs(triangles.mean(axis=1)[:,:2]-xy)<.0028,axis=1)
    up=np.cross(triangles[:,1]-triangles[:,0],triangles[:,2]-triangles[:,0])[:,2]>0
    flat=np.ptp(triangles[:,:,2],axis=1)<1.e-8
    faces=triangles[near&flat&up]
    if not len(faces):
        raise ValueError('no horizontal support faces in the KZ pocket')
    return float(faces[:,:,2].max())
