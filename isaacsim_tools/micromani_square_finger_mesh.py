"""Check both gripping fingers against the authored square peg surface at sampled physics poses."""
import numpy as np
import warp as wp
from scipy.spatial.transform import Rotation

from micromani_clearance import _intersections, stage_triangles


class SquareFingerMeshes:
    def __init__(self, peg, finger_surfaces):
        self.device = wp.get_preferred_device()

        def mesh(vertices):
            return wp.Mesh(points=wp.array(vertices, dtype=wp.vec3, device=self.device),
                           indices=wp.array(np.arange(len(vertices)), dtype=wp.int32, device=self.device))

        self.peg = mesh(peg)
        self.fingers = []
        for visual, collision in finger_surfaces:
            first = (mesh(visual), len(visual)//3)
            second = first if np.array_equal(visual, collision) else (mesh(collision), len(collision)//3)
            self.fingers.append((first, second))

    @classmethod
    def from_stage(cls, stage, peg_path):
        peg = stage_triangles(stage, peg_path+'/Mesh', peg_path)
        fingers = []
        for index in (1,2):
            path = f'/micromanipulator/link_finger{index}_left'
            fingers.append([stage_triangles(stage, path+'/'+subtree, path) for subtree in ('visuals','collisions')])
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
            matrices = wp.array(relative, dtype=wp.mat44, device=self.device)
            for key, (model, faces) in zip(('visual','collision'), surfaces):
                label = f'finger{finger_index}_{key}'
                if key == 'collision' and model is surfaces[0][0]:
                    results[label] = list(results[f'finger{finger_index}_visual'])
                    continue
                hits = wp.zeros(len(poses), dtype=wp.int32, device=self.device)
                wp.launch(_intersections, (len(poses),faces), inputs=[model.id,self.peg.id,matrices,hits],
                          device=self.device)
                results[label] = np.flatnonzero(hits.numpy()).tolist()
        return results
