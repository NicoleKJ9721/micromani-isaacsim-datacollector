"""Privileged geometric checks for the 5 mm square peg and 4 mm square bore."""
import itertools
import numpy as np


def held_square(peg_pose, finger_axis, contact_points):
    """Measure free length from the insertion end to the nearest loaded contact."""
    up = peg_pose[:3, 2]
    unit = np.asarray(finger_axis, dtype=float)
    cosine = abs(up @ unit) / np.linalg.norm(unit)
    tilt = float(np.degrees(np.arccos(np.clip(cosine, -1, 1))))
    bilateral = len(contact_points) == 2 and all(len(points) for points in contact_points)
    exposure = None
    if bilateral:
        heights = (np.concatenate(contact_points) - peg_pose[:3, 3]) @ up
        exposure = float(heights.min() * 1000)
    return {'bilateral': bool(bilateral), 'exposed_mm': exposure, 'axis_error_deg': tilt,
            'passed': bool(bilateral and exposure >= 3.2 and tilt < 2.)}


def square_bore_clearance(peg_pose, block_pose, width_mm):
    """Signed minimum wall clearance in mm over the occupied depth, including tilt and yaw."""
    rotation = block_pose[:3, :3].T @ peg_pose[:3, :3]
    offset = block_pose[:3, :3].T @ (peg_pose[:3, 3] - block_pose[:3, 3]) * 1000
    half = width_mm / 2
    local = np.array(list(itertools.product((-half, half), (-half, half), (0., 5.))))
    vertices = local @ rotation.T + offset
    overlap = list(vertices[(vertices[:, 2] >= 0) & (vertices[:, 2] <= 3)])
    for index, vertex in enumerate(vertices):
        for bit in (1, 2, 4):
            other = index ^ bit
            if other <= index:
                continue
            edge = vertices[other] - vertex
            for boundary in (0., 3.):
                if min(vertex[2], vertices[other, 2]) < boundary < max(vertex[2], vertices[other, 2]):
                    overlap.append(vertex + edge * ((boundary - vertex[2]) / edge[2]))
    return float(2 - np.abs(np.asarray(overlap)[:, :2]).max()) if overlap else None


def configure_square_finger_contacts(stage):
    """Support grip forces at positive surface separation, in the trial session layer."""
    from pxr import Usd, UsdPhysics
    if stage.GetEditTarget().GetLayer() != stage.GetSessionLayer():
        raise ValueError('square contact setup requires the session layer')
    paths = []
    for index in (1,2):
        root = stage.GetPrimAtPath(f'/micromanipulator/link_finger{index}_left/collisions')
        active = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.CollisionAPI)]
        if not active:
            raise ValueError(f'no active mesh for left finger {index}')
        for prim in active:
            prim.GetAttribute('physxCollision:restOffset').Set(1.5e-6)
            prim.GetAttribute('physxCollision:contactOffset').Set(3e-6)
            paths.append(str(prim.GetPath()))
    return paths
