"""Check both gripping fingers against the authored square peg surface at sampled physics poses."""
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation

from micromani_clearance import _intersections, stage_triangles


def _mesh(vertices, device):
    return wp.Mesh(points=wp.array(vertices, dtype=wp.vec3, device=device),
                   indices=wp.array(np.arange(len(vertices)), dtype=wp.int32, device=device))


def _surface(vertices, device):
    lo, hi = vertices.min(axis=0), vertices.max(axis=0)
    return _mesh(vertices, device), len(vertices)//3, (lo+hi)/2, (hi-lo)/2


def _surface_hits(surface, obstacle, lo, hi, transforms, device):
    model, faces, center, half = surface
    rotation = transforms[:,:3,:3]
    centers = rotation @ center + transforms[:,:3,3]
    radii = np.abs(rotation) @ half
    candidates = np.flatnonzero(np.all((centers-radii <= hi+1e-6) & (centers+radii >= lo-1e-6), axis=1))
    if not len(candidates):
        return []
    matrices = wp.array(transforms[candidates], dtype=wp.mat44, device=device)
    hits = wp.zeros(len(candidates), dtype=wp.int32, device=device)
    wp.launch(_intersections, (len(candidates), faces), inputs=[model.id, obstacle.id, matrices, hits], device=device)
    return candidates[np.flatnonzero(hits.numpy())].tolist()


class SquareTrayMesh:
    """Test the actual peg surface against the fixed tray CAD at each recorded physics pose."""
    def __init__(self, peg, tray):
        self.device = wp.get_preferred_device()
        self.origin = (tray.min(0) + tray.max(0)) / 2
        local = tray - self.origin
        self.tray = _mesh(local, self.device)
        self.lo, self.hi = local.min(0), local.max(0)
        self.peg = _surface(peg, self.device)

    def intersections(self, poses):
        poses = np.asarray(poses)
        transforms = np.broadcast_to(np.eye(4), (len(poses),4,4)).copy()
        transforms[:,:3,:3] = Rotation.from_quat(poses[:,[4,5,6,3]]).as_matrix()
        transforms[:,:3,3] = poses[:,:3] - self.origin
        return _surface_hits(self.peg, self.tray, self.lo, self.hi, transforms, self.device)


class SquareFingerMeshes:
    def __init__(self, peg, finger_surfaces):
        self.device = wp.get_preferred_device()

        self.peg = _mesh(peg, self.device)
        self.lo,self.hi = peg.min(axis=0),peg.max(axis=0)
        self.fingers = []
        for visual, collision in finger_surfaces:
            first = _surface(visual, self.device)
            second = first if np.array_equal(visual, collision) else _surface(collision, self.device)
            self.fingers.append((first, second))

    @classmethod
    def from_stage(cls, stage, peg_path, *, side='left'):
        peg = stage_triangles(stage, peg_path+'/Mesh', peg_path)
        fingers = []
        for index in (1,2):
            path = f'/micromanipulator/link_finger{index}_{side}'
            fingers.append((stage_triangles(stage, path+'/visuals', path),
                            stage_triangles(stage, path, path, enabled_colliders=True)))
        return cls(peg, fingers)

    def intersections(self, samples):
        poses = np.asarray(samples, dtype=float)
        if poses.ndim != 3 or poses.shape[1:] != (3,7) or not len(poses):
            raise ValueError('expected physics poses [step, peg/finger1/finger2, xyz+wxyz]')
        rotations = Rotation.from_quat(poses[:,:,[4,5,6,3]].reshape(-1,4)).as_matrix().reshape(-1,3,3,3)
        inverse = rotations[:,0].transpose(0,2,1)
        results = {}
        for finger_index, surfaces in enumerate(self.fingers, 1):
            relative = np.broadcast_to(np.eye(4),(len(poses),4,4)).copy()
            relative[:,:3,:3] = inverse @ rotations[:,finger_index]
            relative[:,:3,3] = (inverse @ (poses[:,finger_index,:3] - poses[:,0,:3])[...,None])[...,0]
            for key, (model, faces, center, half) in zip(('visual','collision'), surfaces):
                label = f'finger{finger_index}_{key}'
                if key == 'collision' and model is surfaces[0][0]:
                    results[label] = list(results[f'finger{finger_index}_visual'])
                    continue
                results[label] = _surface_hits((model, faces, center, half), self.peg, self.lo, self.hi,
                                               relative, self.device)
        return results


def square_contact_pairs(peg, holder, samples):
    poses=np.asarray(samples)
    return {'peg':peg.intersections(poses[:,:3]), 'holder':holder.intersections(poses[:,[3,1,2]])}
