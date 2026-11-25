"""Test captured rigid mesh poses from the microscope grasp fixture (CAD Python with VTK)."""
import json
import sys
from pathlib import Path

import numpy as np


def polydata(vertices, faces):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray
    points = vtk.vtkPoints()
    points.SetData(numpy_to_vtk(np.ascontiguousarray(vertices, dtype=float), deep=True))
    triangles = vtk.vtkCellArray()
    triangles.SetData(numpy_to_vtkIdTypeArray(np.arange(0, faces.size + 1, 3, dtype=np.int64), deep=True),
                      numpy_to_vtkIdTypeArray(np.asarray(faces, dtype=np.int64).ravel(), deep=True))
    poly = vtk.vtkPolyData()
    poly.SetPoints(points)
    poly.SetPolys(triangles)
    return poly


def pose_matrices(samples):
    from scipy.spatial.transform import Rotation
    samples = np.asarray(samples, dtype=float)
    result = np.broadcast_to(np.eye(4), (*samples.shape[:-1], 4, 4)).copy()
    rotation = Rotation.from_quat(samples[..., [4, 5, 6, 3]].reshape(-1, 4))
    result[..., :3, :3] = rotation.as_matrix().reshape(*samples.shape[:-1], 3, 3)
    result[..., :3, 3] = samples[..., :3] * 1000
    return result


def accepted(rows, minimum_force, displacement_um, drop_mm, face_contacts):
    return (len(rows) == 4 and all(not row['overlap_steps']
                                  and 0 <= row['seated_flange_gap_um'] <= 2
                                  and 0 <= row['final_flange_gap_um'] <= 18 for row in rows.values())
            and all(face_contacts) and all(f > 1e-5 for f in minimum_force)
            and displacement_um < 50 and drop_mm > 1.)


def contact_features(pose, flange_z, contact_rows):
    rows = []
    for reading in contact_rows:
        xyz = (np.asarray(reading['xyz'], dtype=float).reshape(-1, 3) * 1000 - pose[:3, 3]) @ pose[:3, :3]
        normals = np.asarray(reading['normals'], dtype=float).reshape(-1, 3) @ pose[:3, :3]
        radius = np.linalg.norm(xyz[:, :2], axis=1)
        face = (np.abs(xyz[:, 2] - flange_z) < .008) & (radius > 2.5) & (np.abs(normals[:, 2]) > .9)
        # Closest distance to the finite CAD cylinder, including its end circle.
        axial_distance = np.maximum(0., np.maximum(flange_z - xyz[:, 2], xyz[:, 2] - 1.2))
        barrel = (np.hypot(radius - 2.5, axial_distance) < .008) & (np.abs(normals[:, 2]) < .5)
        feature = np.array([str(path).rsplit('/', 1)[-1] for path in reading['collider']], dtype=str)
        face &= feature == 'Flange'
        barrel &= feature == 'Barrel'
        rows.append({'outer_barrel': bool(any(barrel)), 'flange_plane': bool(any(face))})
    return rows


def audit(directory):
    import vtk
    meshes = np.load(directory / 'geometry.npz')
    poses = pose_matrices(np.load(directory / 'poses.npy'))
    samples = json.loads((directory / 'grip.json').read_text())

    def local_vertices(key, body):
        pose = meshes[body + '_pose']
        return (meshes[key] - pose[3, :3] * 1000) @ pose[:3, :3].T

    sleeve = local_vertices('sleeve', 'sleeve')
    visual_sleeve = polydata(sleeve, meshes['sleeve_faces'])
    barrel = local_vertices('sleeve_Barrel', 'sleeve')
    flange = local_vertices('sleeve_Flange', 'sleeve')
    active_sleeve = polydata(np.concatenate([barrel, flange]),
                             np.concatenate([meshes['sleeve_Barrel_faces'], meshes['sleeve_Flange_faces'] + len(barrel)]))
    # The 9 mm flange is the only part of the sleeve extending beyond radius 4 mm.
    flange_z = sleeve[np.linalg.norm(sleeve[:, :2], axis=1) > 4, 2].max()
    if not np.isclose(flange_z, .5, atol=.005):
        raise ValueError('unexpected sleeve mesh or grasp face')
    inv_sleeve = np.linalg.inv(poses[:, 0])
    seated = samples['seating']['physics_step']
    if samples.get('free', {}).get('physics_step', len(poses)-1) != len(poses)-1:
        raise ValueError('last recorded physics step differs from camera step')
    results = {}
    for i in (1, 2):
        body = f'finger{i}'
        relative = inv_sleeve @ poses[:, i]
        for kind in ('visual', 'collision'):
            key = f'{body}_{kind}'
            points = local_vertices(key, body)
            detector = vtk.vtkCollisionDetectionFilter()
            detector.SetInputData(0, visual_sleeve if kind == 'visual' else active_sleeve)
            detector.SetInputData(1, polydata(points, meshes[key + '_faces']))
            transform = vtk.vtkMatrix4x4()
            detector.SetMatrix(0, vtk.vtkMatrix4x4())
            detector.SetMatrix(1, transform)
            detector.SetBoxTolerance(0.)
            detector.SetCellTolerance(0.)
            detector.SetCollisionModeToFirstContact()
            overlaps = []
            for step, mat in enumerate(relative):
                transform.DeepCopy(mat.ravel())
                detector.Update()
                if detector.GetNumberOfContacts():
                    overlaps.append(step)
            row = {'overlap_steps': overlaps}
            for step, label in ((seated, 'seated'), (-1, 'final')):
                axis = relative[step, 2]
                row[label + '_flange_gap_um'] = float(((points @ axis[:3] + axis[3]).min() - flange_z) * 1000)
            results[key] = row
    forces = np.asarray([[r['force'] for r in frame] for frame in samples['history']])
    travel = float(np.linalg.norm(np.asarray(samples['end']) - samples['start']) * 1e6)
    report = {'physics_steps_checked': len(poses), 'finger_meshes': results,
              'hold_force_min_N': forces.min(0).tolist(), 'hold_force_final_N': forces[-1].tolist(),
              'hold_displacement_um': travel, 'opened_jaws_drop_mm': samples['release_drop_mm'],
              'frame_sim_time_s': samples['time']}
    supported_features = contact_features(poses[seated, 0], flange_z, samples['seating']['contacts'])
    free_features = contact_features(poses[-1, 0], flange_z, samples['free']['contacts'])
    face_contacts = [r['flange_plane'] for r in supported_features]
    report['physics_hz'] = samples['physics_hz']
    report['camera_elevation_deg'] = samples['camera_elevation_deg']
    report['camera_azimuths_deg'] = samples['camera_azimuths_deg']
    report['supported_finger_contacts'] = supported_features
    report['free_finger_contacts'] = free_features
    report['seated_frame_sim_time_s'] = samples['seating']['time']
    report['seating_and_free_hold_passed'] = bool(accepted(results, forces.min(0), travel, samples['release_drop_mm'], face_contacts))
    report['free_simultaneous_contact_passed'] = all(r['outer_barrel'] and r['flange_plane'] for r in free_features)
    report['passed'] = report['seating_and_free_hold_passed'] and report['free_simultaneous_contact_passed']
    (directory / 'grasp_check.json').write_text(json.dumps(report, indent=2))
    return report


if __name__ == '__main__':
    result = audit(Path(sys.argv[1]))
    print(json.dumps(result, indent=2))
    sys.exit(0 if result['passed'] else 1)
