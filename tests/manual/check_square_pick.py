"""Commission the L2 square pickup in the published tray. Writes diagnostics, not a training episode."""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'isaacsim_tools'))


def main(out, drive_limit_n, insertion=False):
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting'})
    try:
        import carb
        import omni.usd
        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation, RigidPrim
        from isaacsim.sensors.camera import Camera
        from PIL import Image
        from pxr import UsdGeom, UsdPhysics
        from scipy.spatial.transform import Rotation
        from micromani_lerobot_schema import (STAGE_PATH, DEFAULT_HOME_ACTION, ARTICULATION_ROOT,
                                             CAMERA_SPECS, CONTROL_ORDER, JOINT_LIMITS)
        from micromani_robot_calibration import tcp
        from micromani_collect_isaac import get_dof_names, apply_control_action
        from micromani_motion import drive_targets
        from micromani_grip_sensing import create_finger_sensors
        from micromani_square_quality import held_square, square_bore_clearance
        from micromani_record_session import synchronize_cameras

        for setting in ('/exts/isaacsim.core.throttling/enable_async', '/app/asyncRendering',
                        '/app/asyncRenderingLowLatency', '/omni/replicator/asyncRendering'):
            carb.settings.get_settings().set(setting, False)
        out.mkdir(parents=True, exist_ok=False)
        ctx = omni.usd.get_context()
        if ctx.open_stage(STAGE_PATH) is False:
            raise RuntimeError(STAGE_PATH)
        for _ in range(50):
            app.update()
        stage = ctx.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        base = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(
            stage.GetPrimAtPath('/micromanipulator/base_link'))).T
        for index in (1, 2):
            joint = stage.GetPrimAtPath(f'/micromanipulator/joints/joint_finger{index}_left')
            UsdPhysics.DriveAPI.Get(joint, 'linear').GetMaxForceAttr().Set(drive_limit_n)
        peg_path = '/World/TableParts/peg_L2_2'
        world = World(stage_units_in_meters=1., physics_dt=1 / 960, rendering_dt=1 / 30)
        sensors = create_finger_sensors(dt=1 / 960)
        world.reset()
        for sensor in sensors.values():
            sensor.initialize()
            sensor.add_raw_contact_data_to_frame()
        def body(path):
            view = RigidPrim(path, reset_xform_properties=False, prepare_contact_sensors=False)
            view.initialize()
            return view
        peg = body(peg_path)
        block = body('/World/TableParts/block_1') if insertion else None
        if insertion:
            # Set KZ up before moving the robot. The block and peg remain dynamic throughout the trial.
            _, quat = block.get_world_poses()
            block.set_world_poses(np.array([[.008, -.100, .19701]], dtype=np.float32), quat)
            block.set_velocities(np.zeros((1, 6), dtype=np.float32))
        finger = body('/micromanipulator/link_finger1_left')
        robot = Articulation(ARTICULATION_ROOT)
        robot.initialize()
        indices = {n: i for i, n in enumerate(get_dof_names(robot))}
        cameras = {}
        for name in ('global', 'left_wrist'):
            spec = CAMERA_SPECS[name]
            c = Camera(prim_path=spec['prim_path'], resolution=spec['resolution'], frequency=30)
            c.initialize()
            c.add_rgb_to_frame()
            cameras[name] = c
        for _ in range(12):
            world.render()
        def pose(view):
            xyz, quat = view.get_world_poses()
            result = np.eye(4)
            result[:3, 3] = xyz[0]
            result[:3, :3] = Rotation.from_quat(quat[0][[1, 2, 3, 0]]).as_matrix()
            return result
        q = np.array(DEFAULT_HOME_ACTION)
        q[5], q[6] = -math.pi / 2, .0031
        def position(action):
            return (base @ tcp(action, 'left'))[:3, 3]
        jac = np.column_stack([(position(q + np.eye(14)[i] * 1e-5) - position(q)) / 1e-5
                               for i in range(3)])
        center = pose(peg)[:3, 3].copy()
        def target(z, jaw):
            dest = q.copy()
            dest[:3] += np.linalg.solve(jac, [center[0], center[1], z] - position(q))
            dest[6] = jaw
            for value, name in zip(dest, CONTROL_ORDER):
                low, high = JOINT_LIMITS[name]
                if not low <= value <= high:
                    raise ValueError((name, value, low, high))
            return dest
        insertion_samples = []
        def move(dest, steps, smooth=False, check_bore=False):
            nonlocal q
            start = q.copy()
            for tick in range(1, steps + 1):
                u = tick / steps
                if smooth:
                    u = u**3 * (10 + u * (-15 + 6*u))
                q = start + (dest - start) * u
                drive_targets(robot, indices, q)
                world.step(render=False)
                if check_bore:
                    clearance = square_bore_clearance(pose(peg), pose(block), 3.98)
                    if clearance is not None:
                        insertion_samples.append(clearance)
                        if clearance < 0.:
                            raise RuntimeError(f'square peg crossed the bore wall by {-clearance:.6f} mm')
                if round(float(world.current_time)*960) % 32 == 0:
                    world.render()

        rows = {}
        def measure(name):
            while round(world.current_time * 960) % 32:
                move(q, 1)
            for _ in range(4):
                world.render()
            images = synchronize_cameras(world, cameras)
            for camera, (rgb, _) in images.items():
                Image.fromarray(rgb).save(out / f'{name}_{camera}.png')
            part = pose(peg)
            contacts, forces = [], []
            for i in (1, 2):
                active = [r for r in sensors['left', i].get_current_frame()['contacts']
                          if peg_path in (r['body0'], r['body1']) and np.linalg.norm(r['impulse']) > 0]
                contacts.append([r['position'] for r in active])
                forces.append(sum(float(np.linalg.norm(r['impulse'])) * 960 for r in active))
            row = held_square(part, pose(finger)[:3, 0], contacts)
            row.update(sim_time_s=float(world.current_time), peg_origin_m=part[:3, 3].tolist(),
                       finger_force_N=forces)
            rows[name] = row
            print(name, json.dumps(row), flush=True)
            return part[2, 3]

        q = target(.204, .0031)
        apply_control_action(robot, indices, q.tolist())
        move(q, 480)
        initial = measure('settled')
        move(target(.2008, .0031), 3072)
        move(target(.2005, .0031), 960)
        move(target(.2005, .001968), 1152)
        move(q, 192)
        measure('closed')
        move(target(.2035, .001968), 2880)
        move(q, 192)
        lifted = measure('lifted')
        rise = 1000 * (lifted - initial)
        result = dict(drive_limit_per_finger_N=drive_limit_n, peg=peg_path, commanded_lift_mm=3., measured_lift_mm=rise, phases=rows,
                      passed=bool(2.8 <= rise <= 3.2 and rows['closed']['passed'] and rows['lifted']['passed']))
        (out / 'pickup.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        if insertion and result['passed']:
            initial_block = pose(block)[:3, 3].copy()
            def align_part(xyz, speed_mm_s, check_bore=False):
                # Re-measure the held peg at each transfer. Command only the robot's joint drives.
                delta = np.asarray(xyz) - pose(peg)[:3, 3]
                dest = q.copy()
                dest[:3] += np.linalg.solve(jac, delta)
                for value, name in zip(dest, CONTROL_ORDER):
                    lo, hi = JOINT_LIMITS[name]
                    if not lo <= value <= hi:
                        raise ValueError(f'{name} target beyond travel')
                steps = max(32, math.ceil(1.875 * np.linalg.norm(delta) * 1000 / speed_mm_s * 960))
                move(dest, steps, smooth=True, check_bore=check_bore)
            lifted_xyz = pose(peg)[:3, 3].copy()
            safe_z = .210
            align_part([*lifted_xyz[:2], safe_z], 2.5)
            align_part([*initial_block[:2], safe_z], 3.5)
            # A square has four equivalent face pairings. Correct measured yaw in free space.
            relative = pose(block)[:3, :3].T @ pose(peg)[:3, :3]
            angle = (math.atan2(relative[1, 0], relative[0, 0]) + math.pi / 4) % (math.pi / 2) - math.pi / 4
            dest = q.copy()
            dest[4] -= angle
            if not JOINT_LIMITS[CONTROL_ORDER[4]][0] <= dest[4] <= JOINT_LIMITS[CONTROL_ORDER[4]][1]:
                raise ValueError('peg orientation cannot be aligned within the yaw-stage travel')
            dest[:3] += np.linalg.solve(jac, position(q) - position(dest))
            move(dest, max(64, math.ceil(1.875 * abs(math.degrees(angle)) / .5 * 960)), smooth=True)
            align_part(initial_block + [0., 0., .006], 2.5)
            align_part(initial_block + [0., 0., .0032], .8)
            measure('aligned')
            align_part(initial_block + [0., 0., .00004], .18, check_bore=True)
            move(q, 320, check_bore=True)
            measure('inserted')
            dest = q.copy()
            dest[6] = .0033
            move(dest, 1440, check_bore=True)
            dest = q.copy()
            dest[:3] += np.linalg.solve(jac, [0, 0, .010])
            move(dest, 5760, check_bore=True)
            measure('released')
            block_end, peg_end = pose(block), pose(peg)
            axial_error = float((block_end[:3, :3].T @ (peg_end[:3, 3] - block_end[:3, 3]))[2]) * 1000
            drift = float(np.linalg.norm(block_end[:3, 3] - initial_block))*1000
            result.update(bottom_error_mm=axial_error, block_drift_mm=drift,
                          minimum_wall_clearance_mm=min(insertion_samples) if insertion_samples else None)
            result['passed'] = bool(insertion_samples and abs(axial_error)<.1 and drift<.2 and
                                    not rows['released']['bilateral'])
        (out / 'quality.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        return result['passed']
    except Exception:
        import traceback
        if out.exists() and not (out / 'error.log').exists():
            (out / 'error.log').write_text(traceback.format_exc())
        traceback.print_exc()
        sys.stderr.flush()
        raise
    finally:
        app.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--drive-limit-n', required=True, type=float)
    parser.add_argument('--insertion', action='store_true', help='continue a verified pickup to the square bore at KZ')
    args = parser.parse_args()
    sys.exit(0 if main(args.out, args.drive_limit_n, args.insertion) else 1)
