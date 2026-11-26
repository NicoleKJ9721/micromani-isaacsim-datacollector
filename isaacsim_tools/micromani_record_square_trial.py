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


def advance_square_physics(world, bodies, pose_batch, check_batch):
    """Keep a measured pose for every physics step, including initial settling."""
    world.step(render=False)
    readings = [body.get_world_poses() for body in bodies]
    pose_batch.append([np.r_[xyz[0], quat[0]] for xyz,quat in readings])
    if len(pose_batch) >= 32:
        check_batch()


class SquareTrialFailure(Exception):
    """A physically unsuccessful episode with valid sensor data."""


class LiftInterrupted(Exception):
    """Stop the current lift and check whether a retry from the pocket is possible."""


class InsertionInterrupted(Exception):
    def __init__(self, reason, height_mm, force_n):
        super().__init__(reason)
        self.reading = dict(reason=reason,height_mm=height_mm,force_N=force_n)


def validate_fast_clock(fit, physics_hz, split_fingers):
    if not fit or fit.get('hz') != 1920 or physics_hz != 480 or not split_fingers:
        raise ValueError('GPU 480 Hz requires the 1920 Hz contact reference and split fingers')


def main(out, drive_limit_n, level, slot, seed, sensor_frames=0, schedule=None, physics_hz=None, grip_replay=None, split_fingers=False, pick_height_mm=2.5, formal=False, drive_error_seed=None, gpu_480=False):
    if formal and (schedule is None or sensor_frames):
        raise ValueError('formal square recording requires a scheduled full trial')
    fit = json.loads(grip_replay.read_text()) if grip_replay else None
    if fit is not None:
        if fit.get('kind') != 'square_contact_replay' or not fit.get('passed') or fit.get('mesh_hits'):
            raise ValueError('expected an independently passed square contact replay')
        if fit.get('peg_collision','stage') != 'stage' or fit['drive_cap_N'] != drive_limit_n:
            raise ValueError('square stock collider or jaw drive differs from calibrated replay')
    if gpu_480:
        validate_fast_clock(fit, physics_hz, split_fingers)
    elif fit is not None:
        if physics_hz is not None and physics_hz != fit['hz']:
            raise ValueError('physics rate differs from calibrated replay')
        physics_hz = fit['hz']
    elif physics_hz == 480:
        raise ValueError('select --gpu-480 for the tested 480 Hz solver')
    physics_hz = physics_hz or 960
    rest_um = fit['rest_um'] if fit else 1.5
    contact_um = rest_um+2. if fit else 3.
    ticks_per_frame = physics_hz//30
    from micromani_square_randomization import square_drive_error_seed, square_plan_entry
    if drive_error_seed is None:
        drive_error_seed = square_drive_error_seed(seed)
    plan = square_plan_entry(json.loads(schedule.read_text())['rows'],seed,level,slot) if schedule else {}
    recording = None
    phase_cost = None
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
        from scipy.spatial import ConvexHull
        from micromani_robot_calibration import tcp, TCP_OFFSETS
        from micromani_collect_isaac import get_dof_names, apply_control_action, get_control_state, read_force_torque
        from micromani_motion import drive_targets
        from micromani_square_motion import SquareStroke, InsertionMonitor, SquareLoadedTurn
        from micromani_square_trajectory import audit, HELD_PHASES, sampled_grip_drift
        from micromani_clearance import PlatformClearance, stage_triangles
        from micromani_square_events import recorded_events
        from micromani_square_finger_mesh import SquareFingerMeshes, SquareTrayMesh, square_contact_pairs
        from micromani_square_bore_mesh import PLATE, SquareBoreMesh, support_height, configure_square_seat_contacts
        from micromani_grip_sensing import create_finger_sensors, read_grip_sensors
        from micromani_square_quality import allow_idle_stock_sleep, TrayPartSpeeds, tray_body_view, held_square, free_pin_lengths_mm, fingers_clear_square_stroke, square_contact_patch, pick_band_evidence, square_bore_clearance, axial_sweep_clearance, square_entry_target, configure_square_finger_contacts, ready_to_unload, early_single_contact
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
        contact_paths = configure_square_finger_contacts(stage,rest_um,contact_um)
        if split_fingers:
            import hashlib
            from micromani_square_partition import ASSET, author_partition, live_shape_hits
            original_paths = contact_paths
            contact_paths = author_partition(stage, original_paths)
            (out/'finger_partition.json').write_text(json.dumps(dict(originals=original_paths, active=contact_paths,
                source_sha256=hashlib.sha256(ASSET.read_bytes()).hexdigest(), rest_um=rest_um,contact_um=contact_um),indent=2))
        configure_square_seat_contacts(stage)
        base = np.asarray(UsdGeom.XformCache().GetLocalToWorldTransform(
            stage.GetPrimAtPath('/micromanipulator/base_link'))).T
        for index in (1, 2):
            joint = stage.GetPrimAtPath(f'/micromanipulator/joints/joint_finger{index}_left')
            UsdPhysics.DriveAPI.Get(joint, 'linear').GetMaxForceAttr().Set(drive_limit_n)
        from micromani_square_recording import SquareRecording, SquareScenePoses
        from micromani_square_randomization import lights, reset_square, seat_square_stock, operator_style
        from micromani_sim_contract import SimContract
        from micromani_microscope import load_config as microscope_config, apply_to_stage
        from micromani_error_injection import load_config as error_config
        from micromani_square_reach import plan_square_pickup, square_alignment_target, reachable_pick_offset, pick_half_opening_m, square_pick_heights, square_transit_height
        microscope = microscope_config()
        microscope['target_world_m'] = [.008, -.100, .200]
        apply_to_stage(stage, microscope)
        lighting = lights(stage, seed)
        contract = SimContract(json.loads((ROOT/'config/simulation_data_contract.json').read_text()),
                               microscope=microscope,wrist_lowpass=True)
        width = [3.95,3.98,3.99][level-1]
        peg_path = f'/World/TableParts/peg_L{level}_{slot}'
        stage.GetPrimAtPath(peg_path).GetAttribute('physxRigidBody:sleepThreshold').Set(1e-8)
        world = World(stage_units_in_meters=1., physics_dt=1 / physics_hz, rendering_dt=1 / 30)
        sensors = create_finger_sensors(dt=1 / physics_hz)
        if gpu_480:
            from pxr import PhysxSchema
            context = world.get_physics_context()
            scene_api = PhysxSchema.PhysxSceneAPI.Get(stage, context.prim_path)
            context.enable_gpu_dynamics(True)
            context.set_broadphase_type('GPU')
            context.set_solver_type('TGS')
            context.enable_ccd(True)
            scene_api.CreateEnableStabilizationAttr().Set(False)
            scene_api.CreateEnableExternalForcesEveryIterationAttr().Set(True)
        world.reset()
        if gpu_480:
            engine = dict(gpu_dynamics=bool(context.is_gpu_dynamics_enabled()),
                          broadphase=context.get_broadphase_type(), solver=context.get_solver_type(),
                          external_forces_every_iteration=bool(scene_api.GetEnableExternalForcesEveryIterationAttr().Get()),
                          stabilization=bool(scene_api.GetEnableStabilizationAttr().Get()),
                          scene_ccd=bool(scene_api.GetEnableCCDAttr().Get()),
                          physics_dt=world.get_physics_dt())
            (out/'active_engine.json').write_text(json.dumps(engine, indent=2))
            if (not engine['gpu_dynamics'] or engine['broadphase'].upper() != 'GPU'
                    or engine['solver'].upper() != 'TGS' or not engine['external_forces_every_iteration']
                    or engine['stabilization'] or not math.isclose(engine['physics_dt'], 1/480, abs_tol=1e-9)):
                raise RuntimeError(f'480 Hz solver settings were not applied: {engine}')
        stock_bodies = tray_body_view(stage, world.physics_sim_view)
        stock_paths = list(stock_bodies.prim_paths)
        stock_speed = TrayPartSpeeds(stock_paths)
        block_path = '/World/TableParts/block_1'
        sleep_settings = allow_idle_stock_sleep(stage, stock_paths, peg_path, block_path)
        if split_fingers:
            hits = live_shape_hits(stage, contact_paths)
            (out/'live_shape_rays.json').write_text(json.dumps(hits,indent=2))
            if not all(row['found'] for row in hits.values()):
                raise RuntimeError('a partitioned finger collider is missing in the live PhysX scene')
        for sensor in sensors.values():
            sensor.initialize()
            sensor.add_raw_contact_data_to_frame()
        def body(path):
            view = RigidPrim(path, reset_xform_properties=False, prepare_contact_sensors=False)
            view.initialize()
            return view
        peg = body(peg_path)
        block = body(block_path)
        original, _ = peg.get_world_poses()
        peg_reset = reset_square(peg, original[0], width, 4.2, rng)
        peg_reset['support'] = seat_square_stock(stage, ctx.get_stage_id(), peg_path, peg)
        block_reset = reset_square(block, [.008,-.100,.19701], 6., 6.2, rng)
        finger = body('/micromanipulator/link_finger1_left')
        second_finger = body('/micromanipulator/link_finger2_left')
        wrist_body = body('/micromanipulator/link6_left')
        audit_bodies = (peg, finger, second_finger, block)
        tip_hulls = []
        for index in (1, 2):
            path = f'/micromanipulator/link_finger{index}_left'
            points = np.unique(stage_triangles(stage, path+'/visuals', path), axis=0)
            tip_hulls.append(points[ConvexHull(points).vertices])
        tray_top_m = float(stage_triangles(stage, PLATE)[:, 2].max())
        platform = PlatformClearance.from_stage(stage)
        grasp_meshes = SquareFingerMeshes.from_stage(stage, peg_path)
        tray_mesh = SquareTrayMesh(stage_triangles(stage,peg_path+'/Mesh',peg_path),
                                  stage_triangles(stage,'/World/OperationTable'))
        tray_hits = []
        holder_finger_meshes = SquareFingerMeshes.from_stage(stage,'/World/TableParts/block_1')
        bore_mesh = SquareBoreMesh.from_stage(stage,peg_path,'/World/TableParts/block_1')
        insertion_end_z_mm = float(bore_mesh.vertices[:,2].min())
        seat_floor = support_height(stage)
        cad_steps = 0
        min_cad_wall = None
        min_floor = None
        pose_batch = []
        mesh_steps = 0
        mesh_hits = {}
        holder_hits = {}
        def check_grasp_batch():
            nonlocal mesh_steps, mesh_hits, holder_hits, tray_hits
            if not pose_batch:
                return
            first_step = round(world.current_time * physics_hz) - len(pose_batch) + 1
            batch=np.asarray(pose_batch)
            hits=square_contact_pairs(grasp_meshes,holder_finger_meshes,batch)
            mesh_steps += len(batch)
            mesh_hits = {k:[first_step+i for i in v] for k,v in hits['peg'].items() if v}
            holder_hits = {k:[first_step+i for i in v] for k,v in hits['holder'].items() if v}
            tray_hits = [first_step+i for i in tray_mesh.intersections(batch[:,0])]
            if tray_hits:
                np.savez_compressed(out/'square_tray_contact_failure.npz', peg=batch[:,0],
                                    first_physics_step=first_step,physics_hz=physics_hz)
            if mesh_hits:
                np.savez_compressed(out/'square_contact_failure.npz',poses=batch[:,:3],
                                    first_physics_step=first_step,physics_hz=physics_hz)
            if holder_hits:
                np.savez_compressed(out/'square_holder_contact_failure.npz',poses=batch[:,[3,1,2]],
                                    first_physics_step=first_step,physics_hz=physics_hz)
            if mesh_hits or holder_hits:
                source,fail = ('peg',mesh_hits) if mesh_hits else ('holder',holder_hits)
                raise SquareTrialFailure(f'square {source} intersects finger meshes at physics step {min(min(v) for v in fail.values())}')
            if tray_hits:
                raise SquareTrialFailure(f'square peg intersects tray at physics step {tray_hits[0]}')
            pose_batch.clear()
        if gpu_480:
            from collections import defaultdict
            from functools import wraps
            from time import perf_counter
            phase = 'setup'
            phase_cost = defaultdict(lambda: defaultdict(float))
            def timed(label, operation):
                @wraps(operation)
                def measured(*args, **kwargs):
                    start = perf_counter()
                    try:
                        return operation(*args, **kwargs)
                    finally:
                        phase_cost[phase][label] += perf_counter() - start
                return measured
            world.step = timed('physics_world_step_s', world.step)
            world.render = timed('render_s', world.render)
            check_grasp_batch = timed('CAD_batch_s', check_grasp_batch)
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
        descent_z, pick_z, lift_z = square_pick_heights(tray_top_m, pick_height_mm)
        site[2] = pick_z
        solution = plan_square_pickup(base, site, peg_reset['yaw_deg'], width_mm=width)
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
        insertion_monitor = None
        insertion_attempts = []
        loaded_turn = SquareLoadedTurn.from_replay(fit,f'F{level}-{slot}')
        phase_history = []
        minimum_clearance_mm = None
        peak_block_drift_mm = 0.
        phase = 'setup'
        style = operator_style(seed)
        operator_event = None
        max_speed = 0.
        last_truth = None
        grip_reference = None
        phase_stamps = {}
        def mark(name):
            nonlocal phase
            phase = name
            phase_stamps[name] = float(world.current_time)
            phase_history.append(dict(phase=name,sim_time_s=float(world.current_time)))
        def grasp_readback(part, first, second):
            contacts, forces, patches = [], [], []
            for i in (1, 2):
                raw = sensors['left', i].get_current_frame()['contacts']
                points, force, patch = square_contact_patch(raw, peg_path, part, physics_hz)
                contacts.append(points)
                forces.append(force)
                patches.append(patch)
            row = held_square(part, (first[:3, 0], second[:3, 0]), contacts)
            row['free_pin_lengths_mm'] = (free_pin_lengths_mm(part, insertion_end_z_mm, (first, second), tip_hulls)
                                          if row['bilateral'] else None)
            row['passed'] = row['passed'] and fingers_clear_square_stroke(row['free_pin_lengths_mm'])
            row.update(pick_band_evidence((first, second), tip_hulls, tray_top_m),
                       finger_force_N=forces, finger_contacts=patches)
            return row

        def evidence():
            pr = pose(peg); br = pose(block); fr = pose(finger); other = pose(second_finger)
            tcp_pose = pose(wrist_body)
            tcp_pose[:3, 3] += tcp_pose[:3, :3] @ TCP_OFFSETS['left']
            return dict(phase=phase, peg_pose_m=pr.tolist(), block_pose_m=br.tolist(),
                        finger_pose_m=fr.tolist(), second_finger_pose_m=other.tolist(), tcp_pose_m=tcp_pose.tolist(),
                        grasp=grasp_readback(pr, fr, other), width_mm=width, operator_event=operator_event)

        def move(dest, steps, smooth=False, check_bore=False, cruise_s=None, watch_pick=False):
            nonlocal q, max_speed, last_truth, minimum_clearance_mm, peak_force_n, peak_block_drift_mm
            nonlocal cad_steps, min_cad_wall, min_floor, grip_reference
            for value, name in zip(dest, CONTROL_ORDER):
                lo, hi = JOINT_LIMITS[name]
                if not lo <= value <= hi:
                    raise ValueError(f'{name} target {value} outside [{lo},{hi}]')
            start = q.copy()
            profile = SquareStroke(dest-start,cruise_s) if cruise_s is not None else None
            if profile is not None:
                steps = math.ceil(profile.duration*physics_hz)
            if recording:
                recording.errors.on_target(dest)
                if np.any(start != dest):
                    try:
                        platform.check(start, dest)
                    except ValueError as exc:
                        raise SquareTrialFailure(str(exc)) from exc
            pending_lift_stop = None
            for tick in range(1, steps + 1):
                u = tick / steps
                if profile is not None:
                    u = profile.fraction(u*profile.duration)
                elif smooth:
                    u = u**3 * (10 + u * (-15 + 6*u))
                q = start + (dest - start) * u
                if round(float(world.current_time)*physics_hz)%ticks_per_frame == 0:
                    world.render()
                if recording and round(float(world.current_time)*physics_hz)%ticks_per_frame == 0:
                    readings = read_grip_sensors(sensors)
                    fingers = [v for side in ('left','right') for v in readings[side]['finger_contact_n']]
                    truth = evidence()
                    if last_truth is not None:
                        speed = np.linalg.norm(np.asarray(truth['peg_pose_m'])[:3,3] - last_truth) * 30
                        max_speed = max(max_speed, float(speed))
                    last_truth = np.asarray(truth['peg_pose_m'])[:3,3]
                    frame_index = recording.capture(world, cameras, get_control_state(robot, get_dof_names(robot)),
                                     q, fingers, truth)
                    if phase in HELD_PHASES:
                        grasp = truth['grasp']
                        problem = None
                        if not grasp['passed']:
                            problem = (f"square hold lost during {phase} at frame {frame_index}: "
                                       f"bilateral={grasp['bilateral']}, exposed_mm={grasp['exposed_mm']}, "
                                       f"free_pin_lengths_mm={grasp['free_pin_lengths_mm']}, axis_error_deg={grasp['axis_error_deg']}")
                        else:
                            grip_reference,shift_mm,turn_deg = sampled_grip_drift(grip_reference,truth)
                            if shift_mm >= .1 or turn_deg >= 1.:
                                problem = f'square grip changed during {phase}: {shift_mm:.6f} mm, {turn_deg:.6f} deg'
                        if problem:
                            if phase != 'lift':
                                check_grasp_batch()
                                raise SquareTrialFailure(problem)
                            pending_lift_stop = problem
                drive_targets(robot, indices, recording.drive(q, u) if recording else q)
                advance_square_physics(world, audit_bodies, pose_batch, check_grasp_batch)
                if recording:
                    step_number = round(world.current_time * physics_hz)
                    if not stock_speed.observe(stock_bodies.get_velocities(), step_number):
                        check_grasp_batch()
                        raise SquareTrialFailure(f'tray part speed reached {stock_speed.maximum:.6f} m/s on {stock_speed.peak_part} at step {step_number}')
                    _, rounded = read_force_torque(robot, indices, 'HKVL-36A')
                    recording.wrist.update(rounded,1/physics_hz)
                    if pending_lift_stop:
                        check_grasp_batch()
                        raise LiftInterrupted(pending_lift_stop)
                    if watch_pick and recording.applied[6]*1000>width/2+.090:
                        loads=read_grip_sensors(sensors)['left']['finger_contact_n']
                        if max(loads)>1e-5:
                            measured_jaw=get_control_state(robot,get_dof_names(robot))[6]
                            if early_single_contact(loads,measured_jaw,width):
                                check_grasp_batch()
                                return dict(kind='early_single_contact',sim_time_s=float(world.current_time),
                                            measured_jaw_mm=measured_jaw*1000,finger_force_N=loads)
                if check_bore or phase in ('insert','probe','withdraw','release','retreat','return_home'):
                    peg_now, block_now = pose(peg),pose(block)
                    peak_block_drift_mm = max(peak_block_drift_mm,float(np.linalg.norm(block_now[:3,3]-initial_block))*1000)
                    clearance = square_bore_clearance(peg_now,block_now,width)
                    cad_wall = bore_mesh.clearance(peg_now,block_now)
                    if cad_wall is not None:
                        floor_gap = bore_mesh.floor_gap_mm(peg_now,seat_floor)
                        cad_steps += 1
                        min_cad_wall = cad_wall if min_cad_wall is None else min(cad_wall,min_cad_wall)
                        min_floor = floor_gap if min_floor is None else min(floor_gap,min_floor)
                        if cad_wall < 0. or floor_gap < 0. or (clearance is not None and clearance < 0.):
                            step = round(world.current_time*physics_hz)
                            np.savez_compressed(out/'square_seating_failure.npz',peg=peg_now,block=block_now,
                                                support_z_m=seat_floor,physics_step=step,hz=physics_hz,
                                                cad_wall_mm=cad_wall,floor_gap_mm=floor_gap,phase=phase)
                            raise SquareTrialFailure(f'square seating at step {step}: CAD wall {cad_wall:.9f} mm, '
                                                     f'support plane {floor_gap:.9f} mm, nominal wall {clearance} mm')
                    if clearance is not None:
                        insertion_samples.append(clearance)
                        minimum_clearance_mm = min(minimum_clearance_mm,clearance) if minimum_clearance_mm is not None else clearance
                        if clearance < 0.:
                            raise SquareTrialFailure(f'square peg crossed the bore wall by {-clearance:.6f} mm')
                if phase in ('insert','probe') and force_tare is not None:
                    force_n = float(np.linalg.norm(np.asarray(rounded[:3]) - force_tare))
                    peak_force_n = max(peak_force_n, force_n)
                    if insertion_monitor is not None:
                        height_mm = float((peg_now[:3,3]-block_now[:3,3]) @ block_now[:3,2])*1000
                        now = float(world.current_time)
                        reason = (insertion_monitor.contact(now, force_n) if phase=='probe' else
                                  insertion_monitor.observe(now, height_mm, force_n))
                        if reason:
                            check_grasp_batch()
                            raise InsertionInterrupted(reason,height_mm,force_n)
                    elif force_n >= .5:
                        raise SquareTrialFailure(f'left wrist force above pre-contact tare reached {force_n:.4f} N')

        def save_trial(result):
            result['peg_tray_mesh'] = dict(physics_steps_checked=mesh_steps,intersection_steps=tray_hits)
            result['all_tray_part_speed'] = stock_speed.report()
            recording.flush_frame()
            recording.truth.flush()
            result['observed_behaviour'] = recorded_events(recording.directory,result)
            recording.finish_trial(result,formal=formal)
            (out/'quality.json').write_text(json.dumps(result,indent=2,allow_nan=False))
            return result['passed']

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
                move(shifted,math.ceil(t*physics_hz),smooth=True)
                move(original,math.ceil(t*physics_hz),smooth=True)
            pause = style['pauses_s'].get(phase)
            if pause:
                operator_event = {'kind':'pause','duration_s':pause}
                move(q,math.ceil(pause*physics_hz))
            operator_event = None

        rows = {}
        def measure(name):
            while round(world.current_time * physics_hz) % ticks_per_frame:
                move(q, 1)
            for _ in range(4):
                world.render()
            images = synchronize_cameras(world, cameras, shapes=contract.camera_shapes)
            for camera, (rgb, _) in images.items():
                Image.fromarray(rgb).save(out / f'{name}_{camera}.png')
            part = pose(peg)
            row = grasp_readback(part, pose(finger), pose(second_finger))
            if name.startswith('closed'):
                row['passed'] = row['passed'] and row['inside_pick_band']
            row.update(sim_time_s=float(world.current_time), peg_origin_m=part[:3, 3].tolist())
            rows[name] = row
            print(name, json.dumps(row), flush=True)
            if name in ('aligned','inserted') and not row['passed']:
                check_grasp_batch()
                raise SquareTrialFailure(f'square grasp failed at {name}: {row}')
            return part[2, 3]

        nominal_open = pick_half_opening_m(width, 0.)
        q = target(.213, nominal_open)
        initial_robot = q.copy()
        apply_control_action(robot, indices, q.tolist())
        move(q, physics_hz//2)
        check_grasp_batch()
        if mesh_steps != physics_hz//2:
            raise RuntimeError(f'incomplete initial square collision audit: {mesh_steps} steps')
        (out/'physics_initialization.json').write_text(json.dumps(dict(valid=True,checked_steps=mesh_steps)))
        mesh_steps = 0
        initial = measure('settled')
        randomization = dict(physics_hz=physics_hz,seed=seed,level=level,slot=slot,peg=peg_path,peg_reset=peg_reset,
                             block_reset=block_reset,lights=lighting,requested_pick_height_above_tray_mm=pick_height_mm,
                             idle_stock_sleep=dict(applied_before_initial_settle=True, **sleep_settings),
                             seat_contact_model={'floor_rest_um':3.,'holder_rest_um':2.,'holder_contact_um':4.},
                             finger_contact_model={'paths':contact_paths,'rest_um':rest_um,'contact_um':contact_um,'grip_replay':str(grip_replay) if fit else None},initial_pickup=solution,operator_style=style if not sensor_frames else None,schedule=plan,
                             data_origin='scripted_square_peg_simulation',loaded_turn=loaded_turn._asdict())
        if gpu_480:
            randomization['physics_engine'] = engine
        scene_poses = SquareScenePoses(world.physics_sim_view.create_articulation_view(ARTICULATION_ROOT), stock_bodies)
        recording = SquareRecording(out/'raw',STAGE_PATH,contract,'I03 方轴插入方孔 / square peg insertion',
                                    error_config(),drive_error_seed,randomization,physics_hz=physics_hz,scene_poses=scene_poses)
        if gpu_480:
            recording.capture = timed('capture_and_prior_commit_s', recording.capture)
        recording.applied = q.tolist()
        _, rounded = read_force_torque(robot,indices,'HKVL-36A')
        recording.wrist.update(rounded,1/physics_hz)
        if sensor_frames:
            mark('sensor_check')
            probe = target(.2126,nominal_open)
            move(probe, sensor_frames*ticks_per_frame,smooth=True)
            recording.flush_frame()
            result = {'trial_kind':'sensor_check','all_tray_part_speed':stock_speed.report(),'simulated_task_successes':0,'frames':recording.session.frame_count,
                      'seed':seed,'level':level,'slot':slot}
            check_grasp_batch()
            result['peg_tray_mesh'] = dict(physics_steps_checked=mesh_steps,intersection_steps=tray_hits)
            result['finger_mesh_physics_steps'] = mesh_steps
            result['finger_mesh_intersections'] = mesh_hits
            result['holder_finger_intersections'] = holder_hits
            recording.finish(None,result)
            (out/'sensor_check.json').write_text(json.dumps(result,indent=2))
            return True
        mark('free_approach')
        move(target(.20431,nominal_open),0,cruise_s=8.69/rng.uniform(2.5,4.))
        apply_style()
        attempts = []
        home_center = center.copy()
        overtravel_um = fit['overtravel_um'] if fit else 22.
        jaw = width*.0005-overtravel_um*1e-6
        for attempt in range(3):
            planned_offset_mm = 0.
            offset_xy_mm = np.zeros(2)
            if attempt == 0 and plan.get('retry_pick'):
                planned_offset_mm = rng.choice((-1.,1.))*rng.uniform(.3,.5)
                offset_xy_mm = reachable_pick_offset(base,np.array(solution['action']),planned_offset_mm,jac)
                center[:2] += offset_xy_mm*.001
                operator_event = {'kind':'initial_pick_offset','displacement_xy_mm':offset_xy_mm.tolist()}
            mark('pick_approach')
            opening = pick_half_opening_m(width, planned_offset_mm)
            if abs(opening-q[6]) > 1e-12:
                open_target = q.copy()
                open_target[6] = opening
                open_steps = math.ceil(1.875*abs(opening-q[6])*1000/.8*physics_hz)
                move(open_target,open_steps,smooth=True)
            move(target(descent_z,opening),math.ceil(1.875 * abs(position(q)[2]-descent_z)*1e3 / rng.uniform(.75,1.) * physics_hz),smooth=True)
            apply_style()
            mark('pick_descent')
            move(target(pick_z,opening),math.ceil(1.875 * .3 / .25 * physics_hz),smooth=True)
            mark('close')
            early_contact=None
            if fit or planned_offset_mm:
                # Enter slow closing before a displaced pin can reach either finger.
                preclose=width*.0005+(abs(planned_offset_mm)+.090)*.001
                early_contact=move(target(pick_z,preclose),math.ceil(1.875*(opening-preclose)*1000/.8*physics_hz),
                                   smooth=True,watch_pick=True)
                close_speed=fit['terminal_jaw_speed_cap_mm_s'] if fit else .12
            else:
                close_speed=.8
            if early_contact is None:
                early_contact=move(target(pick_z,jaw),math.ceil(1.875*(q[6]-jaw)*1000/close_speed*physics_hz),
                                   smooth=True,watch_pick=True)
            if early_contact is None:
                move(q,round(.3*physics_hz))
            else:
                operator_event=early_contact
            closed_key = 'closed' if attempt==0 else f'closed_retry{attempt}'
            lift_key = 'lifted' if attempt==0 else f'lifted_retry{attempt}'
            measure(closed_key)
            rise = 0.
            picked = False
            lift_interruption = None
            if early_contact is None and rows[closed_key]['passed']:
                grip_reference = None
                mark('lift')
                try:
                    move(target(lift_z,jaw),math.ceil(1.875 * 3./.9*physics_hz),smooth=True)
                    move(q,round(.2*physics_hz))
                    lifted = measure(lift_key)
                    rise = 1000 * (lifted - initial)
                    if 2.8 <= rise <= 3.2 and rows[lift_key]['passed']:
                        apply_style()
                        picked = True
                except LiftInterrupted as failure:
                    lift_interruption = str(failure)
                    rise = 1000 * (pose(peg)[2,3] - initial)
            attempts.append(dict(attempt=attempt+1, planned_displacement_xy_mm=offset_xy_mm.tolist(), descent_full_opening_mm=opening*2000, early_contact=early_contact,
                                 lifted_mm=rise, closed=closed_key, lifted=lift_key if lift_key in rows else None, passed=picked,
                                 lift_interruption=lift_interruption))
            operator_event = None
            if picked:
                break
            if attempt == 2:
                break
            # Re-open in place only when the peg is still in its original pocket.
            part = pose(peg)[:3,3]
            if abs(part[2]-initial) > .0001 or np.linalg.norm(part[:2]-(home_center[:2]-offset)) > .00025:
                break
            operator_event = {'kind':'retry_pick','previous_attempt':attempt+1,'early_contact':early_contact}
            mark('pick_retry')
            opened=q.copy()
            opened[6]=opening
            move(opened,math.ceil(1.875*(opening-q[6])*1000/.8*physics_hz),smooth=True)
            retreat=q.copy()
            retreat[:3] += np.linalg.solve(jac,[0,0,.001])
            move(retreat,math.ceil(1.875/.8*physics_hz),smooth=True)
            center[:2] = part[:2] + offset
            above=target(.20431,opening)
            retreat_mm=np.linalg.norm(position(above)-position(q))*1000
            move(above,max(ticks_per_frame,math.ceil(1.875*retreat_mm/.8*physics_hz)),smooth=True)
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
                seconds = np.linalg.norm(delta)*1000/speed_mm_s
                move(dest,0,check_bore=check_bore,cruise_s=seconds)
            lifted_xyz = pose(peg)[:3, 3].copy()
            bounds = []
            for path in stock_paths:
                vertices = stage_triangles(stage, path+'/Mesh', path)
                bounds.append([vertices.min(axis=0), vertices.max(axis=0)])
            body_transforms = stock_bodies.get_transforms()
            up = Rotation.from_quat(body_transforms[:,3:]).as_matrix()[:,2,:]
            transfer = square_transit_height(np.asarray(bounds),body_transforms[:,2],up,
                                             stock_paths.index(peg_path),tray_top_m)
            safe_z = max(lifted_xyz[2],transfer['peg_origin_m'])
            transfer['commanded_origin_m'] = float(safe_z)
            (out/'transfer_height.json').write_text(json.dumps(transfer,indent=2))
            mark('carry')
            align_part([*lifted_xyz[:2], safe_z], 1.)
            midpoint = (lifted_xyz[:2] + initial_block[:2])/2 + np.array(style['carry_midpoint_offset_mm'])*.001
            operator_event = {'kind':'free_transfer_waypoint','offset_mm':style['carry_midpoint_offset_mm']}
            align_part([*midpoint, safe_z], rng.uniform(2.,4.))
            operator_event = None
            align_part([*initial_block[:2], safe_z], rng.uniform(2.,4.))
            def orient_held_square():
                measured = np.asarray(get_control_state(robot,get_dof_names(robot)))
                try:
                    goal = square_alignment_target(measured,base,pose(peg),pose(block))
                except ValueError as exc:
                    raise SquareTrialFailure(str(exc)) from exc
                # Add a measured correction to the existing command, preserving the injection and jaw preload.
                dest = q.copy()
                dest[:6] += goal[:6] - measured[:6]
                turn_deg = np.linalg.norm(np.degrees(goal[3:6]-measured[3:6]))
                tip_distance_mm = np.linalg.norm(position(dest)-position(q))*1000
                duration = loaded_turn.duration(turn_deg,tip_distance_mm)
                move(dest,max(2*ticks_per_frame,math.ceil(duration*physics_hz)),smooth=True)
                move(q,physics_hz//6)

            def above_block(height_m):
                current = pose(block)
                return current[:3,3] + current[:3,2]*height_m

            def entry_target():
                return square_entry_target(pose(peg), pose(block), width)

            if loaded_turn.additional_close_um:
                operator_event = {'kind':'loaded_jaw_preload','additional_close_um':loaded_turn.additional_close_um}
                move(loaded_turn.jaw_target(q),round(.2*physics_hz),smooth=True)
                move(q,round(.05*physics_hz))
                operator_event = None
            orient_held_square()
            align_part(above_block(.006), 2.5)
            mark('approach_bore')
            align_part(entry_target()[0], .8)
            mark('align')
            approach_checks = []
            def check_entry():
                nonlocal operator_event
                for correction in range(3):
                    move(q,round(.2*physics_hz))
                    margin = axial_sweep_clearance(pose(peg),pose(block),width,seat_gap_mm=0.)
                    approach_checks.append({'sim_time_s':float(world.current_time),'predicted_wall_gap_mm':margin})
                    if margin is not None and margin > 0.:
                        return
                    if correction == 2:
                        raise SquareTrialFailure(f'square bore approach has no clear axial stroke: {margin} mm')
                    operator_event = {'kind':'precontact_correction','attempt':correction+1}
                    target_xyz, best_gap = entry_target()
                    if best_gap <= 0.:
                        orient_held_square()
                        target_xyz, _ = entry_target()
                    align_part(target_xyz,.25)
                    operator_event = None

            check_entry()
            measure('aligned')
            apply_style()
            move(q,round(.2*physics_hz))
            force_tare = np.asarray(read_force_torque(robot, indices, 'HKVL-36A')[1][:3])
            if plan.get('retry_insert') or plan.get('correction_demo'):
                low,high = (1.5,3.) if plan.get('retry_insert') else (1.,2.)
                dx_mm = rng.choice((-1,1))*rng.uniform(low,high)*(4.-width)
                block_frame = pose(block)
                lateral = block_frame[:3,0]*(dx_mm*.001)
                operator_event = {'kind':'planned_entry_offset','dx_mm':dx_mm}
                mark('probe')
                align_part(above_block(.0032)+lateral,.20)
                # Approach the solid rim from above. Keep the lowest peg corner on the free side.
                part, seat = pose(peg),pose(block)
                relative = seat[:3,:3].T @ part[:3,:3]
                corner_depth = .5*width*.001*np.abs(relative[2,:2]).sum()
                insertion_monitor = InsertionMonitor(float(world.current_time),3.2)
                contact_stop = None
                try:
                    align_part(above_block(.003003+corner_depth)+lateral,.15,check_bore=True)
                    move(q,physics_hz,check_bore=True)
                except InsertionInterrupted as stop:
                    contact_stop = dict(kind='probe_contact',sim_time_s=float(world.current_time),**stop.reading)
                    insertion_attempts.append(contact_stop)
                finally:
                    insertion_monitor = None
                probe_load = float(np.linalg.norm(np.asarray(read_force_torque(robot,indices,'HKVL-36A')[1][:3])-force_tare))
                predicted = axial_sweep_clearance(pose(peg),pose(block),width,seat_gap_mm=0.)
                if contact_stop is None and predicted is not None and predicted < 0:
                    insertion_attempts.append(dict(kind='precontact_correction',requested_dx_mm=dx_mm,
                                                   predicted_wall_gap_mm=predicted,measured_wrist_change_N=probe_load))
                operator_event = {'kind':'withdraw_and_recenter','dx_mm':dx_mm}
                part,seat = pose(peg),pose(block)
                backoff = .0003 if plan.get('retry_insert') else .0001
                align_part(part[:3,3]+seat[:3,2]*backoff,.18,check_bore=True)
                align_part(entry_target()[0],.20,check_bore=True)
                operator_event = None
                mark('align')
                check_entry()
            for attempt in range(3):
                entry_peg = pose(peg)[:3,3]
                entry_block = pose(block)
                normal = entry_block[:3,2]
                height = (entry_peg-entry_block[:3,3]) @ normal
                force_tare = np.asarray(read_force_torque(robot, indices, 'HKVL-36A')[1][:3])
                insertion_monitor = InsertionMonitor(float(world.current_time),float(height)*1000)
                mark('insert')
                try:
                    align_part(entry_peg+normal*(.0002-height),.18,check_bore=True)
                    insertion_monitor = None
                    move(q,physics_hz//3,check_bore=True)
                    # Make the last descent in world Z from the measured lowest CAD corner.
                    gap_mm = bore_mesh.floor_gap_mm(pose(peg),seat_floor)
                    dest = q.copy()
                    dest[:3] += np.linalg.solve(jac,[0.,0.,(.001-gap_mm)*.001])
                    move(dest,3*physics_hz,smooth=True,check_bore=True)
                    insertion_attempts.append(dict(kind='completed_stroke',attempt=attempt+1))
                    break
                except InsertionInterrupted as stop:
                    insertion_monitor = None
                    insertion_attempts.append(dict(kind='interrupted_stroke',attempt=attempt+1,**stop.reading))
                    if attempt == 2:
                        raise SquareTrialFailure(f'exhausted square insertion retries: {stop}') from stop
                    operator_event = {'kind':'insertion_retry','attempt':attempt+2,**stop.reading}
                    mark('withdraw')
                    part,seat = pose(peg),pose(block)
                    height = (part[:3,3]-seat[:3,3]) @ seat[:3,2]
                    # Withdraw axially until the bottom clears the entrance before moving laterally.
                    lift = max(.0003,.0032-height)
                    align_part(part[:3,3]+seat[:3,2]*lift,.18,check_bore=True)
                    align_part(entry_target()[0],.20,check_bore=True)
                    operator_event = None
                    mark('align')
                    check_entry()
            result['precontact_alignment'] = approach_checks
            result['insertion_attempts'] = insertion_attempts
            measure('inserted')
            part = pose(peg)
            gap = bore_mesh.floor_gap_mm(part,seat_floor)
            wall_gap = bore_mesh.clearance(part,pose(block))
            loads = rows['inserted']['finger_force_N']
            result['before_unload'] = dict(floor_gap_mm=gap,wall_gap_mm=wall_gap,finger_load_N=loads)
            if not ready_to_unload(gap,wall_gap,loads):
                raise SquareTrialFailure(f'square pin not ready to unload: {result["before_unload"]}')
            dest = q.copy()
            mark('release')
            # Unload the fingers before opening wide, with the pin already supported.
            dest[6] = width*.0005+.000070
            move(dest,round(1.5*physics_hz),smooth=True,check_bore=True)
            move(q,round(.6*physics_hz),check_bore=True)
            dest = q.copy()
            dest[6] = width*.0005+.00061
            move(dest,round(1.4*physics_hz),smooth=True,check_bore=True)
            dest = q.copy()
            dest[:3] += np.linalg.solve(jac, [0, 0, .010])
            mark('retreat')
            move(dest,6*physics_hz, smooth=True, check_bore=True)
            measure('released')
            block_end, peg_end = pose(block), pose(peg)
            axial_error = float((block_end[:3, :3].T @ (peg_end[:3, 3] - block_end[:3, 3]))[2]) * 1000
            drift = float(np.linalg.norm(block_end[:3, 3] - initial_block))*1000
            released_seat = bore_mesh.seat_measurement(peg_end, block_end, seat_floor)
            result.update(released_seat=released_seat, bottom_error_mm=axial_error, block_drift_mm=drift,
                          minimum_wall_clearance_mm=min(insertion_samples) if insertion_samples else None)
            result['passed'] = bool(insertion_samples and released_seat['seated'] and abs(axial_error)<.1 and drift<.2 and
                                    max(rows['released']['finger_force_N']) <= 1e-5)
            if result['passed']:
                mark('return_home')
                # First regain the empty pregrasp height, then traverse above the tray.
                travel_z = q.copy()
                travel_z[:3] += np.linalg.solve(jac, [0, 0, max(0.,position(initial_robot)[2]-position(q)[2])])
                dz_s = abs(position(travel_z)[2]-position(q)[2]) * 1000 / 3.
                move(travel_z, max(ticks_per_frame, math.ceil(1.875 * dz_s * physics_hz)), smooth=True, check_bore=True)
                distance_mm = np.linalg.norm(position(initial_robot)-position(q))*1000
                rotation_deg = np.max(np.abs(np.degrees(initial_robot[3:6]-q[3:6])))
                jaw_mm = abs(initial_robot[6]-q[6])*1000
                move(initial_robot,0,cruise_s=max(distance_mm/3.5,rotation_deg/2.,jaw_mm/.75),check_bore=True)
                move(q,physics_hz//3, check_bore=True)
                final_block,final_peg = pose(block),pose(peg)
                final_offset = final_block[:3,:3].T @ (final_peg[:3,3]-final_block[:3,3])
                final_wall = square_bore_clearance(final_peg,final_block,width)
                final_seat = bore_mesh.seat_measurement(final_peg, final_block, seat_floor)
                result.update(final_seat=final_seat, final_seated_height_mm=float(final_offset[2])*1000,
                              maximum_block_drift_mm=peak_block_drift_mm,final_wall_clearance_mm=final_wall)
                result['passed'] = bool(final_seat['seated'] and abs(final_offset[2]) < .0001 and peak_block_drift_mm<.2
                                        and final_wall is not None and final_wall>=0.)
        result.update(phase_times_s=phase_stamps,phase_history=phase_history,maximum_workpiece_speed_m_s=max_speed)
        check_grasp_batch()
        result['finger_mesh_physics_steps'] = mesh_steps
        result['finger_mesh_intersections'] = mesh_hits
        result['holder_finger_intersections'] = holder_hits
        result['seating_mesh'] = dict(occupied_steps=cad_steps,minimum_cad_wall_mm=min_cad_wall,
                                      minimum_floor_plane_gap_mm=min_floor,support_z_m=seat_floor)
        recording.flush_frame()
        recording.truth.flush()
        trajectory = audit(recording.directory, microscope)
        result['trajectory_audit'] = trajectory
        result['peak_wrist_force_above_tare_physics_N'] = peak_force_n if force_tare is not None else None
        result['fail_reasons'] = trajectory['fail_reasons'].copy()
        if peak_force_n >= .5:
            result['fail_reasons'].append('physics_wrist_force_limit')
        if not result['passed']:
            result['fail_reasons'].append('physical_pickup_or_seating')
        result['passed'] = not result['fail_reasons']
        return save_trial(result)
    except SquareTrialFailure as failure:
        if recording is None:
            report = dict(valid=False, checked_steps=mesh_steps, reason=str(failure), schedule=plan, formal=formal,
                          peg_tray=tray_hits, finger_peg=mesh_hits, finger_holder=holder_hits)
            (out/'physics_initialization.json').write_text(json.dumps(report,indent=2))
            print('SQUARE_INITIALIZATION_FAILED', failure, flush=True)
            return False
        result = dict(passed=False, fail_reasons=[str(failure)], sim_time_s=float(world.current_time),
                      phase_times_s=phase_stamps,phase_history=phase_history, phases=rows, insertion_attempts=insertion_attempts,
                      peak_wrist_force_above_tare_physics_N=peak_force_n if force_tare is not None else None,
                      minimum_wall_clearance_mm=minimum_clearance_mm,
                      finger_mesh_physics_steps=mesh_steps, finger_mesh_intersections=mesh_hits, holder_finger_intersections=holder_hits,
                      seating_mesh=dict(occupied_steps=cad_steps,minimum_cad_wall_mm=min_cad_wall,
                                        minimum_floor_plane_gap_mm=min_floor,support_z_m=seat_floor))
        save_trial(result)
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
        try:
            if phase_cost is not None:
                (out/'phase_wall_seconds.json').write_text(json.dumps(phase_cost,indent=2))
        except OSError as error:
            print(f'Could not write phase timings: {error}', file=sys.stderr)
        app.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--drive-limit-n', required=True, type=float)
    parser.add_argument('--level', choices=[1,2,3],type=int,required=True)
    parser.add_argument('--slot', choices=[1,2,3],type=int,required=True)
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--sensor-frames', type=int, default=0, help='commission five camera streams without running an insertion')
    parser.add_argument('--drive-error-seed', type=int, help='reproduce the drive errors of a recorded episode')
    parser.add_argument('--schedule', type=Path, help='T3 schedule with the exact seed and pocket')
    parser.add_argument('--gpu-480', action='store_true', help='use the tested GPU TGS settings at 480 Hz')
    parser.add_argument('--physics-hz', type=int, choices=(480,960,1920))
    parser.add_argument('--grip-replay',type=Path,help='use jaw drive, solver clock and contact settings from a passed square pickup')
    parser.add_argument('--split-fingers',action='store_true',help='use separate SDFs for each model-left tip and shank')
    parser.add_argument('--pick-height-mm',type=float,default=2.5,help='closed square pickup height above tray, 2.0 to 2.8 mm')
    parser.add_argument('--formal',action='store_true',help='label scheduled trials with their verified outcome and count passing demonstrations')
    args=parser.parse_args()
    sys.exit(0 if main(args.out,args.drive_limit_n,args.level,args.slot,args.seed,args.sensor_frames,args.schedule,args.physics_hz,args.grip_replay,args.split_fingers,args.pick_height_mm,formal=args.formal,drive_error_seed=args.drive_error_seed,gpu_480=args.gpu_480) else 1)
