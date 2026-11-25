"""Commission the five-camera square-peg recording path on the published WLT tray."""
import argparse
import json
import math
import random
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'isaacsim_tools'))


class SquareTrialFailure(Exception):
    """A physically unsuccessful episode with valid sensor data."""


def main(out, drive_limit_n, level, slot, seed, sensor_frames=0, schedule=None):
    from micromani_square_randomization import square_plan_entry
    plan = square_plan_entry(json.loads(schedule.read_text())['rows'],seed,level,slot) if schedule else {}
    recording = None
    rng = random.Random(seed)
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
        from micromani_collect_isaac import get_dof_names, apply_control_action, get_control_state, read_force_torque
        from micromani_motion import drive_targets
        from micromani_clearance import PlatformClearance
        from micromani_square_finger_mesh import SquareFingerMeshes
        from micromani_grip_sensing import create_finger_sensors, read_grip_sensors
        from micromani_square_quality import held_square, square_bore_clearance, configure_square_finger_contacts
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
        contact_paths = configure_square_finger_contacts(stage)
        base = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(
            stage.GetPrimAtPath('/micromanipulator/base_link'))).T
        for index in (1, 2):
            joint = stage.GetPrimAtPath(f'/micromanipulator/joints/joint_finger{index}_left')
            UsdPhysics.DriveAPI.Get(joint, 'linear').GetMaxForceAttr().Set(drive_limit_n)
        from micromani_square_recording import SquareRecording
        from micromani_square_randomization import lights, reset_square, operator_style
        from micromani_sim_contract import SimContract
        from micromani_microscope import load_config as microscope_config, apply_to_stage
        from micromani_error_injection import load_config as error_config
        from micromani_square_reach import pickup
        microscope = microscope_config()
        microscope['target_world_m'] = [.008, -.100, .200]
        apply_to_stage(stage, microscope)
        lighting = lights(stage, seed)
        contract = SimContract(json.loads((ROOT/'config/simulation_data_contract.json').read_text()),
                               microscope=microscope,wrist_lowpass=True)
        width = [3.95,3.98,3.99][level-1]
        peg_path = f'/World/TableParts/peg_L{level}_{slot}'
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
        block = body('/World/TableParts/block_1')
        original, _ = peg.get_world_poses()
        peg_reset = reset_square(peg, original[0], width, 4.2, rng)
        block_reset = reset_square(block, [.008,-.100,.19701], 6., 6.2, rng)
        finger = body('/micromanipulator/link_finger1_left')
        second_finger = body('/micromanipulator/link_finger2_left')
        platform = PlatformClearance.from_stage(stage)
        grasp_meshes = SquareFingerMeshes.from_stage(stage, peg_path)
        pose_batch = []
        mesh_steps = 0
        mesh_hits = {}
        def check_grasp_batch():
            nonlocal mesh_steps, mesh_hits
            if not pose_batch:
                return
            first_step = round(world.current_time * 960) - len(pose_batch) + 1
            result = grasp_meshes.intersections(pose_batch)
            mesh_steps += len(pose_batch)
            mesh_hits = {k:[first_step+i for i in v] for k,v in result.items() if v}
            if mesh_hits:
                np.savez_compressed(out/'square_contact_failure.npz', poses=np.array(pose_batch),
                                    first_physics_step=first_step, physics_hz=960)
                raise SquareTrialFailure(f'square stock intersects finger meshes at physics step {min(min(v) for v in mesh_hits.values())}')
            pose_batch.clear()
        robot = Articulation(ARTICULATION_ROOT)
        robot.initialize()
        indices = {n: i for i, n in enumerate(get_dof_names(robot))}
        cameras = {}
        camera_paths = {n: spec['prim_path'] for n, spec in CAMERA_SPECS.items()}
        camera_paths.update(microscope=microscope['prim_paths']['micro'], microscope_roi=microscope['prim_paths']['micro_roi'])
        for name, path in camera_paths.items():
            height, width_px, _ = contract.camera_shapes[name]
            c = Camera(prim_path=path, resolution=(width_px,height), frequency=30)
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
        site = pose(peg)[:3,3].copy()
        site[2] = .2005
        solution = pickup(base, site, peg_reset['yaw_deg'], 'left', True)
        if solution is None: raise ValueError(f'square pickup outside joint travel: {peg_path}')
        q = np.array(solution['action'])
        offset = np.asarray(solution['center_offset_mm'])[:2]*.001
        def position(action):
            return (base @ tcp(action, 'left'))[:3, 3]
        jac = np.column_stack([(position(q + np.eye(14)[i] * 1e-5) - position(q)) / 1e-5
                               for i in range(3)])
        center = pose(peg)[:3, 3].copy()
        center[:2] += offset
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
        force_tare = None
        peak_force_n = 0.
        minimum_clearance_mm = None
        phase = 'setup'
        style = operator_style(seed)
        operator_event = None
        max_speed = 0.
        last_truth = None
        phase_stamps = {}
        def mark(name):
            nonlocal phase
            phase = name
            phase_stamps[name] = float(world.current_time)
        def evidence():
            pr = pose(peg); br = pose(block); fr = pose(finger)
            return dict(phase=phase, peg_pose_m=pr.tolist(), block_pose_m=br.tolist(),
                        finger_pose_m=fr.tolist(), width_mm=width, operator_event=operator_event)

        def move(dest, steps, smooth=False, check_bore=False):
            nonlocal q, max_speed, last_truth, minimum_clearance_mm, peak_force_n
            for value, name in zip(dest, CONTROL_ORDER):
                lo, hi = JOINT_LIMITS[name]
                if not lo <= value <= hi:
                    raise ValueError(f'{name} target {value} outside [{lo},{hi}]')
            start = q.copy()
            if recording:
                recording.errors.on_target(dest)
                if np.any(start != dest):
                    try:
                        platform.check(start, dest)
                    except ValueError as exc:
                        raise SquareTrialFailure(str(exc)) from exc
            for tick in range(1, steps + 1):
                u = tick / steps
                if smooth:
                    u = u**3 * (10 + u * (-15 + 6*u))
                q = start + (dest - start) * u
                if round(float(world.current_time)*960)%32 == 0:
                    world.render()
                if recording and round(float(world.current_time)*960)%32 == 0:
                    readings = read_grip_sensors(sensors)
                    fingers = [v for side in ('left','right') for v in readings[side]['finger_contact_n']]
                    truth = evidence()
                    if last_truth is not None:
                        speed = np.linalg.norm(np.asarray(truth['peg_pose_m'])[:3,3] - last_truth) * 30
                        max_speed = max(max_speed, float(speed))
                    last_truth = np.asarray(truth['peg_pose_m'])[:3,3]
                    recording.append(world, cameras, get_control_state(robot, get_dof_names(robot)),
                                     q, fingers, truth)
                drive_targets(robot, indices, recording.drive(q) if recording else q)
                world.step(render=False)
                if recording:
                    body_states = [view.get_world_poses() for view in (peg,finger,second_finger)]
                    pose_batch.append([np.r_[pos[0],quat[0]] for pos,quat in body_states])
                    if len(pose_batch) >= 32:
                        check_grasp_batch()
                    _, rounded = read_force_torque(robot, indices, 'HKVL-36A')
                    recording.wrist.update(rounded,1/960)
                if check_bore:
                    clearance = square_bore_clearance(pose(peg), pose(block), width)
                    if clearance is not None:
                        insertion_samples.append(clearance)
                        minimum_clearance_mm = min(minimum_clearance_mm,clearance) if minimum_clearance_mm is not None else clearance
                        if clearance < 0.:
                            raise SquareTrialFailure(f'square peg crossed the bore wall by {-clearance:.6f} mm')
                if phase == 'insert' and force_tare is not None:
                    force_n = float(np.linalg.norm(np.asarray(rounded[:3]) - force_tare))
                    peak_force_n = max(peak_force_n, force_n)
                    if force_n >= .5:
                        raise SquareTrialFailure(f'left wrist force above pre-contact tare reached {force_n:.4f} N')

        def apply_style():
            nonlocal operator_event
            delta = style['micro_adjustments'].get(phase)
            if delta:
                original = q.copy()
                shifted = q.copy()
                shifted[:3] += np.linalg.solve(jac,[0., delta['dy_um']*1e-6, 0.])
                # Both halves use the approach speed bound, including the quintic peak.
                t = max(delta['duration_s']/2.,1.875*abs(delta['dy_um'])*.001)
                operator_event = {'kind':'lateral_adjustment', **delta}
                move(shifted,math.ceil(t*960),smooth=True)
                move(original,math.ceil(t*960),smooth=True)
            pause = style['pauses_s'].get(phase)
            if pause:
                operator_event = {'kind':'pause','duration_s':pause}
                move(q,math.ceil(pause*960))
            operator_event = None

        rows = {}
        def measure(name):
            while round(world.current_time * 960) % 32:
                move(q, 1)
            for _ in range(4):
                world.render()
            images = synchronize_cameras(world, cameras, shapes=contract.camera_shapes)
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

        q = target(.213, .0031)
        initial_robot = q.copy()
        apply_control_action(robot, indices, q.tolist())
        move(q, 480)
        initial = measure('settled')
        randomization = dict(seed=seed,level=level,slot=slot,peg=peg_path,peg_reset=peg_reset,
                             block_reset=block_reset,lights=lighting,
                             finger_contact_model={'paths':contact_paths,'rest_um':1.5,'contact_um':3.},initial_pickup=solution,operator_style=style if not sensor_frames else None,schedule=plan,
                             data_origin='scripted_square_peg_simulation')
        recording = SquareRecording(out/'raw',STAGE_PATH,contract,'I03 方轴插入方孔 / square peg insertion',
                                    error_config(),seed,randomization)
        recording.applied = q.tolist()
        _, rounded = read_force_torque(robot,indices,'HKVL-36A')
        recording.wrist.update(rounded,1/960)
        if sensor_frames:
            mark('sensor_check')
            probe = target(.2126,.0031)
            move(probe, sensor_frames*32,smooth=True)
            result = {'trial_kind':'sensor_check','simulated_task_successes':0,'frames':recording.session.frame_count,
                      'seed':seed,'level':level,'slot':slot}
            check_grasp_batch()
            result['finger_mesh_physics_steps'] = mesh_steps
            result['finger_mesh_intersections'] = mesh_hits
            recording.finish(None,result)
            (out/'sensor_check.json').write_text(json.dumps(result,indent=2))
            return True
        mark('free_approach')
        move(target(.20431,.0031),math.ceil(1.875 * 8.69 / rng.uniform(2.5,4.) * 960),smooth=True)
        apply_style()
        attempts = []
        home_center = center.copy()
        jaw = width*.0005 - .000022
        for attempt in range(3):
            planned_offset_mm = 0.
            if attempt == 0 and plan.get('retry_pick'):
                planned_offset_mm = rng.choice((-1.,1.))*rng.uniform(.3,.5)
                center[0] += planned_offset_mm*.001
                operator_event = {'kind':'initial_pick_offset','dx_mm':planned_offset_mm}
            mark('pick_approach')
            move(target(.2008,.0031),math.ceil(1.875 * abs(position(q)[2]-.2008)*1e3 / rng.uniform(.75,1.) * 960),smooth=True)
            apply_style()
            mark('pick_descent')
            move(target(.2005,.0031),math.ceil(1.875 * .3 / .25 * 960),smooth=True)
            mark('close')
            move(target(.2005,jaw),math.ceil(1.875 * (3.1-jaw*1000)/.8*960),smooth=True)
            move(q, 288)
            closed_key = 'closed' if attempt==0 else f'closed_retry{attempt}'
            lift_key = 'lifted' if attempt==0 else f'lifted_retry{attempt}'
            measure(closed_key)
            rise = 0.
            if rows[closed_key]['passed']:
                mark('lift')
                move(target(.2035,jaw),math.ceil(1.875 * 3./.9*960),smooth=True)
                move(q, 192)
                lifted = measure(lift_key)
                rise = 1000 * (lifted - initial)
            picked = bool(2.8 <= rise <= 3.2 and lift_key in rows and rows[lift_key]['passed'])
            attempts.append(dict(attempt=attempt+1, planned_dx_mm=planned_offset_mm,
                                 lifted_mm=rise, closed=closed_key, lifted=lift_key if lift_key in rows else None, passed=picked))
            operator_event = None
            if picked:
                apply_style()
                break
            if attempt == 2:
                break
            # Re-open in place only when the peg is still in its original pocket.
            part = pose(peg)[:3,3]
            if abs(part[2]-initial) > .0001 or np.linalg.norm(part[:2]-(home_center[:2]-offset)) > .00025:
                break
            operator_event = {'kind':'retry_pick','previous_attempt':attempt+1}
            mark('pick_retry')
            opened=q.copy()
            opened[6]=.0031
            move(opened,math.ceil(1.875*(.0031-q[6])*1000/.8*960),smooth=True)
            retreat=q.copy()
            retreat[:3] += np.linalg.solve(jac,[0,0,.001])
            move(retreat,math.ceil(1.875/.8*960),smooth=True)
            center[:2] = part[:2] + offset
            above=target(.20431,.0031)
            retreat_mm=np.linalg.norm(position(above)-position(q))*1000
            move(above,max(32,math.ceil(1.875*retreat_mm/.8*960)),smooth=True)
        result = dict(drive_limit_per_finger_N=drive_limit_n, peg=peg_path, commanded_lift_mm=3.,
                      measured_lift_mm=rise, phases=rows, pick_attempts=attempts, passed=picked)
        (out / 'pickup.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        if result['passed']:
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
            mark('carry')
            align_part([*lifted_xyz[:2], safe_z], 2.5)
            midpoint = (lifted_xyz[:2] + initial_block[:2])/2 + np.array(style['carry_midpoint_offset_mm'])*.001
            operator_event = {'kind':'free_transfer_waypoint','offset_mm':style['carry_midpoint_offset_mm']}
            align_part([*midpoint, safe_z], rng.uniform(2.,4.))
            operator_event = None
            align_part([*initial_block[:2], safe_z], rng.uniform(2.,4.))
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
            mark('approach_bore')
            align_part(initial_block + [0., 0., .0032], .8)
            mark('align')
            measure('aligned')
            apply_style()
            move(q, 192)
            # The previous stationary dwell is in the same wrist orientation with the peg held.
            force_tare = np.asarray(read_force_torque(robot, indices, 'HKVL-36A')[1][:3])
            mark('insert')
            align_part(initial_block + [0., 0., .00004], .18, check_bore=True)
            move(q, 320, check_bore=True)
            measure('inserted')
            dest = q.copy()
            mark('release')
            dest[6] = .0033
            move(dest, math.ceil(1.875*(.0033-q[6])*1000/.8*960), smooth=True, check_bore=True)
            dest = q.copy()
            dest[:3] += np.linalg.solve(jac, [0, 0, .010])
            mark('retreat')
            move(dest, 5760, smooth=True, check_bore=True)
            measure('released')
            block_end, peg_end = pose(block), pose(peg)
            axial_error = float((block_end[:3, :3].T @ (peg_end[:3, 3] - block_end[:3, 3]))[2]) * 1000
            drift = float(np.linalg.norm(block_end[:3, 3] - initial_block))*1000
            result.update(bottom_error_mm=axial_error, block_drift_mm=drift,
                          minimum_wall_clearance_mm=min(insertion_samples) if insertion_samples else None)
            result['passed'] = bool(insertion_samples and abs(axial_error)<.1 and drift<.2 and
                                    not rows['released']['bilateral'])
            if result['passed']:
                mark('return_home')
                # First regain the empty pregrasp height, then traverse above the tray.
                travel_z = q.copy()
                travel_z[:3] += np.linalg.solve(jac, [0, 0, max(0.,position(initial_robot)[2]-position(q)[2])])
                dz_s = abs(position(travel_z)[2]-position(q)[2]) * 1000 / 3.
                move(travel_z, max(32, math.ceil(1.875 * dz_s * 960)), smooth=True, check_bore=True)
                distance_mm = np.linalg.norm(position(initial_robot)-position(q))*1000
                rotation_deg = np.max(np.abs(np.degrees(initial_robot[3:6]-q[3:6])))
                jaw_mm = abs(initial_robot[6]-q[6])*1000
                move(initial_robot, max(32, math.ceil(1.875 * max(distance_mm/3.5,rotation_deg/2.,jaw_mm/.75)*960)),
                     smooth=True, check_bore=True)
                move(q, 320, check_bore=True)
        result.update(phase_times_s=phase_stamps,maximum_workpiece_speed_m_s=max_speed,
                      trial_kind='recording_commissioning',counted_as_accepted_demonstration=False)
        from micromani_square_trajectory import audit
        check_grasp_batch()
        result['finger_mesh_physics_steps'] = mesh_steps
        result['finger_mesh_intersections'] = mesh_hits
        recording.truth.flush()
        trajectory = audit(recording.directory, microscope)
        result['trajectory_audit'] = trajectory
        result['peak_wrist_force_above_tare_physics_N'] = peak_force_n if force_tare is not None else None
        result['fail_reasons'] = trajectory['fail_reasons'].copy()
        if not result['passed']:
            result['fail_reasons'].append('physical_pickup_or_seating')
        result['passed'] = not result['fail_reasons']
        recording.finish(False if not result['passed'] else None, result)
        (out / 'quality.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        return result['passed']
    except SquareTrialFailure as failure:
        result = dict(trial_kind='recording_commissioning', counted_as_accepted_demonstration=False,
                      passed=False, fail_reasons=[str(failure)], sim_time_s=float(world.current_time),
                      phase_times_s=phase_stamps, phases=rows, peak_wrist_force_above_tare_physics_N=peak_force_n,
                      minimum_wall_clearance_mm=minimum_clearance_mm,
                      finger_mesh_physics_steps=mesh_steps, finger_mesh_intersections=mesh_hits)
        recording.finish(False,result)
        (out/'quality.json').write_text(json.dumps(result, indent=2, allow_nan=False))
        print('SQUARE_TRIAL_FAILED',str(failure),flush=True)
        return False
    except Exception:
        import traceback
        if recording and recording.session.active: recording.interrupt(sys.exc_info()[1])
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
    parser.add_argument('--level', choices=[1,2,3],type=int,required=True)
    parser.add_argument('--slot', choices=[1,2,3],type=int,required=True)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--sensor-frames', type=int, default=0, help='commission five camera streams without running an insertion')
    parser.add_argument('--schedule', type=Path, help='T3 schedule with the exact seed and pocket')
    args=parser.parse_args()
    sys.exit(0 if main(args.out,args.drive_limit_n,args.level,args.slot,args.seed,args.sensor_frames,args.schedule) else 1)
