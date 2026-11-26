"""Randomized square stock and lighting for a local square-peg trial."""
import random
import numpy as np
from micromani_tray_reset import sample_offset


def square_drive_error_seed(seed):
    return random.Random(f'square-drive-errors-{seed}').getrandbits(32)


def lights(stage, seed):
    from pxr import UsdLux, UsdGeom
    rng = random.Random(f'square-lighting-{seed}')
    result = {}
    for prim in stage.Traverse():
        if not prim.HasAPI(UsdLux.LightAPI):
            continue
        light = UsdLux.LightAPI(prim)
        gain, kelvin = rng.uniform(.75, 1.25), rng.uniform(4500., 6500.)
        nominal = light.GetIntensityAttr().Get()
        light.GetIntensityAttr().Set(nominal * gain)
        light.CreateEnableColorTemperatureAttr(True)
        light.CreateColorTemperatureAttr(kelvin)
        info = dict(gain=gain, kelvin=kelvin)
        if prim.IsA(UsdLux.DistantLight):
            angle = rng.uniform(-5., 5.)
            UsdGeom.Xformable(prim).AddRotateYOp(opSuffix='squareTrial').Set(angle)
            info['local_y_rotation_deg'] = angle
        result[str(prim.GetPath())] = info
    return result


def reset_square(view, center, width_mm, pocket_mm, rng):
    from scipy.spatial.transform import Rotation
    delta_x, delta_y, yaw = sample_offset(rng,'square',width_mm,pocket_mm,.3,1.)
    position = np.asarray(center,dtype=float).copy()
    position[:2] += np.array([delta_x, delta_y])*.001
    _, quat = view.get_world_poses()
    original = Rotation.from_quat(quat[0][[1,2,3,0]])
    rotated = Rotation.from_euler('z',yaw,degrees=True) * original
    view.set_world_poses(position[np.newaxis].astype(np.float32),
                         rotated.as_quat()[[3,0,1,2]][np.newaxis].astype(np.float32))
    view.set_velocities(np.zeros((1,6),np.float32))
    return dict(dx_mm=delta_x,dy_mm=delta_y,yaw_deg=yaw)


def seat_square_stock(stage, stage_id, peg_path, peg):
    """Place the reset pin on its pocket floor, then let contact wake its dynamic body."""
    from pxr import PhysicsSchemaTools
    from omni.physx import get_physx_simulation_interface
    from scipy.spatial import ConvexHull
    from scipy.spatial.transform import Rotation
    from micromani_clearance import stage_triangles
    from micromani_square_bore_mesh import PLATE, stock_floor_height

    xyz, quat = peg.get_world_poses()
    mesh_path = peg_path + '/Mesh'
    local = stage_triangles(stage, mesh_path, peg_path)
    surface = Rotation.from_quat(quat[0][[1, 2, 3, 0]]).apply(local) + xyz[0]
    lowest = surface[:, 2].min()
    bottom = np.unique(surface[surface[:, 2] <= lowest + 1e-9, :2], axis=0)
    footprint = bottom[ConvexHull(bottom).vertices]
    floor = stock_floor_height(stage_triangles(stage, PLATE), footprint, lowest)
    gap = sum(stage.GetPrimAtPath(path).GetAttribute('physxCollision:restOffset').Get()
              for path in (PLATE, mesh_path))
    xyz[0, 2] += floor + gap - lowest
    peg.set_world_poses(xyz, quat)
    sim = get_physx_simulation_interface()
    body_id = PhysicsSchemaTools.sdfPathToInt(stage.GetPrimAtPath(peg_path).GetPath())
    sim.put_to_sleep(stage_id, body_id)
    if not sim.is_sleeping(stage_id, body_id):
        raise RuntimeError(f'square stock could not enter rest at the pocket floor: {peg_path}')
    return dict(floor_z_m=floor, rest_gap_m=gap, initial_z_m=float(xyz[0, 2]))


def operator_style(seed):
    """Sample motions performed away from contact, in task coordinates."""
    rng = random.Random(f'square-style-{seed}')
    pauses = {stage:rng.uniform(.3,1.5) for stage in ('free_approach','pick_approach','lift','align')
              if rng.random() < .5}
    corrections = {}
    for stage in ('free_approach','pick_approach'):
        if rng.random() < .3:
            corrections[stage] = {'dy_um':rng.choice((-1,1)) * rng.uniform(20,100),
                                  'duration_s':rng.uniform(.5,1.)}
    return {'pauses_s':pauses, 'micro_adjustments':corrections,
            'carry_midpoint_offset_mm':[rng.uniform(-1,1),rng.uniform(-1,1)]}


def square_plan_entry(rows, seed, level, slot):
    entries = [row for row in rows if row['task']=='T3' and row['seed']==seed]
    if len(entries) != 1:
        raise ValueError(f'expected exactly one T3 entry for seed {seed}, got {len(entries)}')
    row = entries[0]
    if row['tier'] != level or row['pocket'] != f'F{level}-{slot}':
        raise ValueError(f'seed {seed} schedules {row["pocket"]}, requested F{level}-{slot}')
    return row
