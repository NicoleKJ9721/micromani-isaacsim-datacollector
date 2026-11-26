import sys
import unittest
from pathlib import Path

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'isaacsim_tools'))


class SquareMeshTests(unittest.TestCase):
    def test_two_fingers_and_both_surface_types_use_independent_poses(self):
        try:
            from micromani_square_finger_mesh import SquareFingerMeshes
        except ModuleNotFoundError as e:
            if e.name == 'warp':
                self.skipTest('requires the Isaac Warp installation')
            raise
        square = np.array([[0.,0.,0.], [.004,0.,0.], [0.,.004,0.]])
        finger = np.array([[.001,.001,-.001],[.001,.001,.001],[.002,.001,.001]])
        other = finger.copy()
        other[:,0] += .02
        detector = SquareFingerMeshes(square, [(finger,other),(finger,finger)])
        poses = np.zeros((2, 3, 7))
        poses[:,:,3] = 1.
        poses[0,1,0] = .02
        poses[1,2,0] = .02
        found = detector.intersections(poses)
        self.assertEqual(found['finger1_visual'], [1])
        self.assertEqual(found['finger1_collision'], [])
        self.assertEqual(found['finger2_visual'], [0])
        self.assertEqual(found['finger2_collision'], [0])

    def test_holder_can_intersect_a_finger_while_pin_is_clear(self):
        try:
            from micromani_square_finger_mesh import SquareFingerMeshes, square_contact_pairs
        except ModuleNotFoundError as exc:
            if exc.name=='warp':
                self.skipTest('requires the Isaac Warp installation')
            raise
        face=np.array([[0.,0.,0.],[.004,0.,0.],[0.,.004,0.]])
        tip=np.array([[.001,.001,-.001],[.001,.001,.001],[.002,.001,.001]])
        surfaces=[(tip,tip),(tip,tip)]
        pin=SquareFingerMeshes(face,surfaces)
        block=SquareFingerMeshes(face,surfaces)
        poses=np.zeros((4,4,7))
        poses[:,:,3]=1.
        poses[:,0,0]=.3
        poses[:,1:3,0]=.2
        poses[1,1,0]=0.
        poses[3,2,0]=0.
        actual=square_contact_pairs(pin,block,poses)
        self.assertTrue(all(not rows for rows in actual['peg'].values()))
        self.assertEqual(actual['holder']['finger1_collision'],[1])
        self.assertEqual(actual['holder']['finger2_visual'],[3])

    def test_right_arm_reads_both_right_finger_surfaces(self):
        try:
            from micromani_square_finger_mesh import SquareFingerMeshes
        except ModuleNotFoundError as e:
            if e.name=='warp':
                self.skipTest('requires Warp')
            raise
        from unittest.mock import patch
        triangle=np.array([[0.,0.,0.],[.004,0.,0.],[0.,.004,0.]])
        with patch('micromani_square_finger_mesh.stage_triangles',return_value=triangle) as read:
            SquareFingerMeshes.from_stage(None,'/stock',side='right')
        self.assertEqual([call.args[1] for call in read.call_args_list],
                         ['/stock/Mesh']+[f'/micromanipulator/link_finger{i}_right/{kind}'
                                         for i in (1,2) for kind in ('visuals','collisions')])

    def test_peg_crosses_tray_wall_while_neighbors_in_the_batch_remain_clear(self):
        try:
            from micromani_square_finger_mesh import SquareTrayMesh
        except ModuleNotFoundError as exc:
            if exc.name=='warp':
                self.skipTest('requires the Isaac Warp installation')
            raise
        tray_origin=np.array([-.05,-.098,.197])
        wall=tray_origin+np.array([[0.,-.002,-.002],[0.,.002,-.002],[0.,0.,.004]])
        peg=np.array([[-.0005,0.,0.],[.0005,0.,0.],[.0005,0.,.001]])
        guard=SquareTrayMesh(peg,wall)
        poses=np.zeros((3,7))
        poses[:,3]=1.
        poses[:,:3]=tray_origin
        poses[:,0]+=[-.000502,-.000498,.005]
        self.assertEqual(guard.intersections(poses),[1])
