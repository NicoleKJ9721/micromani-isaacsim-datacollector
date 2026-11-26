"""Privileged geometric checks for the 5 mm square peg and 4 mm square bore."""
import itertools
import numpy as np


def tray_body_view(stage, simulation_view):
    from pxr import UsdPhysics
    paths = [str(p.GetPath()) for p in stage.GetPrimAtPath('/World/TableParts').GetChildren()
             if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    view = simulation_view.create_rigid_body_view(paths)
    if not paths or sorted(view.prim_paths) != sorted(paths):
        raise ValueError('live tray rigid bodies differ from the authored tray parts')
    return view


def allow_idle_stock_sleep(stage, stock_paths, peg_path, block_path):
    """Let unhandled stock sleep and wake through normal PhysX contacts after pickup."""
    threshold = 5e-5
    changed = []
    for path in stock_paths:
        if path in (peg_path, block_path):
            continue
        attr = stage.GetPrimAtPath(path).GetAttribute('physxRigidBody:sleepThreshold')
        if attr.Get() == 0.:
            attr.Set(threshold)
            changed.append(path)
    return dict(parts=changed, sleep_threshold=threshold)


class TrayPartSpeeds:
    """Track the maximum linear speed of any tray part, including incidental contacts."""
    def __init__(self, paths):
        self.paths = list(paths)
        self.steps = 0
        self.maximum = 0.
        self.peak_step = None
        self.peak_part = None

    def observe(self, velocities, step):
        velocities = np.asarray(velocities)
        if velocities.shape != (len(self.paths),6) or not np.isfinite(velocities[:,:3]).all():
            raise ValueError('missing or invalid tray part linear velocities')
        speeds = np.linalg.norm(velocities[:,:3], axis=1)
        index = int(np.argmax(speeds))
        peak = float(speeds[index])
        self.steps += 1
        if self.peak_step is None or peak > self.maximum:
            self.maximum = peak
            self.peak_step = step
            self.peak_part = self.paths[index]
        return peak < .2

    def report(self):
        return dict(checked_steps=self.steps,body_count=len(self.paths),body_paths=self.paths,
                    maximum_m_s=self.maximum,peak_part=self.peak_part,peak_step=self.peak_step)


def held_square(peg_pose, finger_axis, contact_points):
    """Measure free length from the insertion end to the nearest loaded contact."""
    up = peg_pose[:3, 2]
    axes = np.atleast_2d(np.asarray(finger_axis, dtype=float))
    cosines = np.abs(axes @ up) / np.linalg.norm(axes, axis=1)
    angles = np.degrees(np.arccos(np.clip(cosines, 0., 1.)))
    tilt = float(angles.max())
    bilateral = len(contact_points) == 2 and all(len(points) for points in contact_points)
    exposure = None
    if bilateral:
        heights = (np.concatenate(contact_points) - peg_pose[:3, 3]) @ up
        exposure = float(heights.min() * 1000)
    return {'bilateral': bool(bilateral), 'exposed_mm': exposure, 'axis_error_deg': tilt, 'finger_axis_errors_deg': angles.tolist(),
            'passed': bool(bilateral and exposure >= 3.2 and tilt < 2.)}


def fingers_clear_square_stroke(lengths_mm):
    """Leave the 3 mm square insertion stroke plus 0.1 mm clearance at both fingertips."""
    return lengths_mm is not None and len(lengths_mm) == 2 and all(length >= 3.1 for length in lengths_mm)


def free_pin_lengths_mm(peg_pose, insertion_end_z_mm, finger_poses, hull_vertices):
    """Axial distance from the square pin's insertion end to each finger's lowest CAD point."""
    axis=peg_pose[:3,2]
    lengths=[]
    for pose,vertices in zip(finger_poses,hull_vertices):
        origin=(pose[:3,3]-peg_pose[:3,3]) @ axis
        lowest=(vertices @ (pose[:3,:3].T @ axis)).min()
        lengths.append(float((origin+lowest)*1000-insertion_end_z_mm))
    return lengths


def square_contact_patch(raw_contacts, peg_path, peg_pose, physics_hz):
    """Preserve the position and raw impulse of each loaded fingertip-to-peg contact."""
    points, patch = [], []
    total_force = 0.
    for contact in raw_contacts:
        if peg_path not in (contact['body0'], contact['body1']):
            continue
        impulse = np.asarray(contact['impulse'])
        magnitude = float(np.linalg.norm(impulse))
        if magnitude == 0.:
            continue
        point = np.asarray(contact['position'])
        points.append(point)
        total_force += magnitude * physics_hz
        local_mm = (point - peg_pose[:3, 3]) @ peg_pose[:3, :3] * 1000
        patch.append(dict(point_peg_mm=local_mm.tolist(), raw_normal_world=np.asarray(contact['normal']).tolist(),
                          raw_impulse_world_Ns=impulse.tolist(), peg_is_body0=contact['body0'] == peg_path))
    return points, total_force, patch


def pick_band_evidence(finger_poses, hull_vertices, tray_top_m):
    """Actual lowest CAD point of each finger, in mm above the WLT tray top."""
    heights = [float((pose[2, 3] - tray_top_m + (vertices @ pose[2, :3]).min()) * 1000)
               for pose, vertices in zip(finger_poses, hull_vertices)]
    return {'lower_edges_above_tray_mm': heights,
            'inside_pick_band': len(heights) == 2 and all(2.0 <= z <= 2.8 for z in heights)}


def square_bore_clearance(peg_pose, block_pose, width_mm):
    """Signed minimum wall clearance in mm over the occupied depth, including tilt and yaw."""
    rotation = block_pose[:3, :3].T @ peg_pose[:3, :3]
    offset = block_pose[:3, :3].T @ (peg_pose[:3, 3] - block_pose[:3, 3]) * 1000
    return _clipped_clearance(rotation, offset, width_mm, 0., 3.)


def _clipped_xy(rotation, offset, width_mm, low_z, high_z):
    half = width_mm / 2
    local = np.array(list(itertools.product((-half, half), (-half, half), (0., 5.))))
    vertices = local @ rotation.T + offset
    overlap = list(vertices[(vertices[:, 2] >= low_z) & (vertices[:, 2] <= high_z)])
    for index, vertex in enumerate(vertices):
        for bit in (1, 2, 4):
            other = index ^ bit
            if other <= index:
                continue
            edge = vertices[other] - vertex
            for boundary in (low_z, high_z):
                if min(vertex[2], vertices[other, 2]) < boundary < max(vertex[2], vertices[other, 2]):
                    overlap.append(vertex + edge * ((boundary - vertex[2]) / edge[2]))
    return np.asarray(overlap).reshape(-1,3)[:,:2]


def _clipped_clearance(rotation, offset, width_mm, low_z, high_z):
    xy = _clipped_xy(rotation, offset, width_mm, low_z, high_z)
    return float(2 - np.abs(xy).max()) if xy.size else None


def square_entry_target(peg_pose, block_pose, width_mm):
    """Centre the swept peg section between the four walls, from a 3.2 mm approach to the seat."""
    rotation = block_pose[:3,:3].T @ peg_pose[:3,:3]
    xy = _clipped_xy(rotation, np.zeros(3), width_mm, -3.2, 3.)
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    midpoint = (lo + hi) / 2
    target = block_pose[:3,3] + block_pose[:3,:3] @ (np.r_[-midpoint, 3.2] * .001)
    return target, float(2 - ((hi - lo) / 2).max())


def axial_sweep_clearance(peg_pose, block_pose, width_mm, seat_gap_mm=.04):
    """Minimum lateral wall gap along a straight downward stroke in the block frame."""
    rotation = block_pose[:3,:3].T @ peg_pose[:3,:3]
    offset = block_pose[:3,:3].T @ (peg_pose[:3,3]-block_pose[:3,3]) * 1000
    travel = offset[2]-seat_gap_mm
    if travel < 0:
        raise ValueError('square peg is already below the planned seating height')
    offset[2] = seat_gap_mm
    # A point in this final-pose slab crosses the bore's 0..3 mm wall at some time during the stroke.
    return _clipped_clearance(rotation, offset, width_mm, -travel, 3.)


def configure_square_finger_contacts(stage, rest_um=1.5, contact_um=3., *, side='left'):
    """Support grip forces at positive surface separation, in the trial session layer."""
    from pxr import Usd, UsdPhysics
    if not 0 <= rest_um < contact_um:
        raise ValueError('finger contact offset must exceed the nonnegative resting offset')
    if stage.GetEditTarget().GetLayer() != stage.GetSessionLayer():
        raise ValueError('square contact setup requires the session layer')
    paths = []
    for index in (1,2):
        root = stage.GetPrimAtPath(f'/micromanipulator/link_finger{index}_{side}/collisions')
        active = [p for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.CollisionAPI)]
        if not active:
            raise ValueError(f'no active mesh for {side} finger {index}')
        for prim in active:
            prim.GetAttribute('physxCollision:restOffset').Set(rest_um*1e-6)
            prim.GetAttribute('physxCollision:contactOffset').Set(contact_um*1e-6)
            paths.append(str(prim.GetPath()))
    return paths


def ready_to_unload(floor_gap_mm, wall_gap_mm, loads_n):
    """Require a supported square pin within 5 µm of the seat while both jaws still carry it."""
    return (0. <= floor_gap_mm <= .005 and wall_gap_mm is not None and wall_gap_mm >= 0.
            and len(loads_n) == 2 and min(loads_n) > 0.)


def early_single_contact(loads_n, measured_jaw_m, width_mm):
    """Detect one-sided contact before the normal final 90 µm of per-jaw closing travel."""
    loaded=[force>1e-5 for force in loads_n]
    return sum(loaded)==1 and measured_jaw_m*1000>width_mm/2+.090
