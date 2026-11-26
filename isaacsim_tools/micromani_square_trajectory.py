"""Trajectory checks for recorded T3 square peg / KZ block episodes."""
import argparse
import itertools
import json
from pathlib import Path

import numpy as np

from micromani_microscope import geometry


HELD_PHASES = {'lift','carry','align','insert','probe','withdraw','approach_bore'}


def relative_pose(finger, peg):
    result = np.eye(4)
    result[:3, :3] = finger[:3, :3].T @ peg[:3, :3]
    result[:3, 3] = finger[:3, :3].T @ (peg[:3, 3] - finger[:3, 3])
    return result


def angle_deg(rotation):
    return float(np.degrees(np.arccos(np.clip((np.trace(rotation) - 1) / 2, -1, 1))))


def grip_drift(reference, current):
    shift = np.linalg.norm(current[:3, 3] - reference[:3, 3]) * 1000
    angle = angle_deg(reference[:3, :3].T @ current[:3, :3])
    return float(shift), angle


def sampled_grip_drift(reference, truth):
    """Return the grasp reference and the largest shift and turn at either recorded finger."""
    peg = np.asarray(truth['peg_pose_m'])
    fingers = [truth['finger_pose_m']]
    if 'second_finger_pose_m' in truth:
        fingers.append(truth['second_finger_pose_m'])
    current = [relative_pose(np.asarray(finger),peg) for finger in fingers]
    if reference is None:
        return current, 0., 0.
    drift = [grip_drift(start,now) for start,now in zip(reference,current,strict=True)]
    return reference, max(shift for shift,_ in drift), max(turn for _,turn in drift)


def projected_box(pose, width_mm, height_mm, camera):
    """Project eight part-local corners, with the origin at the centre of the bottom face."""
    half = width_mm / 2
    corners = np.array(list(itertools.product((-half, half), (-half, half), (0, height_mm)))) / 1000
    rays = corners @ pose[:3, :3].T + pose[:3, 3] - camera['eye']
    forward = np.subtract(camera['target'], camera['eye'])
    forward = forward / np.linalg.norm(forward)
    right = np.cross(forward, [0,0,1])
    right /= np.linalg.norm(right)
    up = np.cross(right, forward)
    depth = rays @ forward
    if np.min(depth) <= 0:
        return {'in_frame': False, 'bounds_px': None}
    w, h = camera['resolution']
    u = w * (.5 + camera['focal_length_mm'] / camera['horizontal_aperture_mm'] * (rays @ right) / depth)
    v = h * (.5 - camera['focal_length_mm'] / camera['vertical_aperture_mm'] * (rays @ up) / depth)
    return {'in_frame': bool(u.min() >= 0 and u.max() < w and v.min() >= 0 and v.max() < h),
            'bounds_px': [float(u.min()), float(v.min()), float(u.max()), float(v.max())]}


def insertion_force(stationary_force, moving_force):
    if not len(stationary_force) or not len(moving_force):
        raise ValueError('missing pre-contact tare or insertion samples')
    delta = np.asarray(moving_force) - np.median(stationary_force, axis=0)
    return float(np.linalg.norm(delta, axis=1).max())


def audit(directory, microscope):
    from micromani_robot_calibration import tcp
    from micromani_square_quality import square_bore_clearance, fingers_clear_square_stroke

    camera = geometry(microscope)['microscope']
    def lines(name):
        return [json.loads(line) for line in (directory / name).read_text().splitlines()]

    frames, truth = lines('frames.jsonl'), lines('expert.jsonl')
    if len(frames) != len(truth) or not frames:
        raise ValueError(f'unpaired frame streams: public={len(frames)}, expert={len(truth)}')
    limits = {'free_approach':4, 'pick_approach':1, 'pick_descent':.3, 'close':.3,
              'lift':1, 'carry':4, 'approach_bore':1, 'align':.3, 'insert':.2, 'release':.3,
              'retreat':4, 'return_home':4, 'probe':.3, 'withdraw':.2, 'pick_retry':1.}
    measured_tcp = 'tcp_pose_m' in truth[0]
    phases = set()
    speed, angular, jaw = {}, {}, {}
    ref = prev = None
    max_slip = max_turn = max_part_speed = 0.
    min_wall = None
    tare, load = [], []
    insertion_peaks = []
    view = {}
    first_outside = None
    moving_with_grip = 0
    held_frames = 0
    missing_grasp = 0
    first_bad_grasp = None
    # A safe return to the stock pocket starts a fresh grasp.
    last_pick_retry = max((i for i,t in enumerate(truth) if t['phase']=='pick_retry'),default=-1)
    for i, (f, t) in enumerate(zip(frames, truth)):
        stamp, phase = f['simulation_time'], t['phase']
        if i != f['frame_index'] or i != t['frame_index'] or abs(stamp-t['sim_time_s']) > 1e-6:
            raise ValueError(f'unpaired frame or timestamp at {i}')
        if prev and prev['phase'] == 'insert' and phase != 'insert':
            if len(tare) >= 6 and load:
                insertion_peaks.append(insertion_force(tare[-6:],load))
            tare,load = [],[]
        phases.add(phase)
        peg, block = [np.asarray(t[k]) for k in ('peg_pose_m','block_pose_m')]
        measured = f['measured_state']
        if ('tcp_pose_m' in t) != measured_tcp:
            raise ValueError(f'inconsistent TCP pose source at frame {i}')
        tip = np.asarray(t['tcp_pose_m']) if measured_tcp else tcp(measured, 'left')
        if tip.shape != (4,4) or not np.isfinite(tip).all():
            raise ValueError(f'invalid TCP pose at frame {i}')
        if prev is not None:
            dt = stamp - prev['stamp']
            if abs(dt - 1/30) > 1e-4:
                raise ValueError(f'non-contiguous sample at {i}: {dt:.6f} s')
            p = prev['phase']
            speed[p] = max(speed.get(p,0), float(np.linalg.norm(tip[:3,3] - prev['tip'][:3,3])) * 1000 / dt)
            angular[p] = max(angular.get(p,0), angle_deg(tip[:3,:3].T @ prev['tip'][:3,:3]) / dt)
            jaw[p] = max(jaw.get(p,0), abs(measured[6] - prev['jaw']) * 1000 / dt)
            for name, pose in [('peg',peg), ('block',block)]:
                max_part_speed = max(max_part_speed, float(np.linalg.norm(pose[:3,3] - prev[name])) / dt)
        prev = {'phase':phase, 'stamp':stamp, 'tip':tip, 'jaw':measured[6],
                'peg':peg[:3,3], 'block':block[:3,3]}
        if phase in HELD_PHASES and i>last_pick_retry:
            ref, slip, angle = sampled_grip_drift(ref,t)
            max_slip, max_turn = max(max_slip, slip), max(max_turn, angle)
            moving_with_grip += 1
            held_frames += 1
            grasp = t.get('grasp')
            if grasp is None:
                missing_grasp += 1
            elif first_bad_grasp is None:
                lengths = grasp.get('free_pin_lengths_mm')
                if not grasp['passed'] or ('free_pin_lengths_mm' in grasp and not fingers_clear_square_stroke(lengths)):
                    first_bad_grasp = i
        if phase == 'align':
            tare.append(f['observation_force_torque'][:3])
        if phase in ('align','probe','insert','release'):
            boxes = {'peg':projected_box(peg, t['width_mm'], 5., camera),
                     'block':projected_box(block, 6., 3., camera)}
            if first_outside is None and not all(b['in_frame'] for b in boxes.values()):
                first_outside = dict(frame=i,phase=phase,boxes=boxes)
            if phase == 'insert':
                view.setdefault('first',boxes)
                view['last'] = boxes
            else:
                view[phase] = boxes
        if phase == 'insert':
            load.append(f['observation_force_torque'][:3])
            clearance = square_bore_clearance(peg, block, t['width_mm'])
            if clearance is not None:
                min_wall = clearance if min_wall is None else min(clearance, min_wall)
    duration = frames[-1]['timestamp'] - frames[0]['timestamp'] + 1/30
    if len(tare) >= 6 and load:
        insertion_peaks.append(insertion_force(tare[-6:],load))
    peak = max(insertion_peaks,default=None)
    angular_limits = {'carry':3., 'free_approach':3., 'pick_approach':1., 'pick_descent':.5,
                      'approach_bore':1., 'align':.5, 'close':.5, 'return_home':3., 'retreat':3., 'probe':.5, 'withdraw':.5, 'pick_retry':1.}
    home_error = np.abs(np.subtract(frames[-1]['measured_state'], frames[0]['measured_state']))
    home_tolerance = ([.0001] * 3 + [np.deg2rad(.1)] * 3 + [.0001]) * 2
    speed_phases = set(speed) & set(limits)
    angle_phases = set(angular) & set(angular_limits)
    checks = {
        'insertion_phases': {'close','lift','carry','align','insert','release','retreat'} <= phases,
        'returns_home': 'return_home' in phases and bool(np.all(home_error <= home_tolerance)),
        'duration_63_to_117_s': 63 <= duration <= 117,
        'translation_speed': bool(speed_phases and all(speed[p] <= limits[p]*1.1 for p in speed_phases)),
        'rotation_speed': bool(angle_phases and all(angular[p] <= angular_limits[p]*1.1 for p in angle_phases)),
        'jaw_speed': max(jaw.values(),default=0) <= 1.1,
        'grip_slip': bool(moving_with_grip and max_slip < .1 and max_turn < 1),
        'held_grasp': bool(moving_with_grip and not missing_grasp and first_bad_grasp is None),
        'part_speed': max_part_speed < .2,
        'left_wrist_load': peak is not None and peak < .5,
        'square_wall': min_wall is not None and min_wall >= 0,
        'microscope_framing': bool('first' in view and first_outside is None)}
    return dict(frame_count=len(frames), duration_s=duration, sample_hz=30, checks=checks,
                tcp_source='rigid_body' if measured_tcp else 'measured_joint_fk',
                fail_reasons=[key for key,passed in checks.items() if not passed],
                speed_by_phase_mm_s=speed, angular_by_phase_deg_s=angular, jaw_by_phase_mm_s=jaw,
                held_grasp=dict(frames=held_frames,missing_frames=missing_grasp,
                                first_failed_frame=first_bad_grasp),
                maximum_part_speed_m_s=max_part_speed, slip_mm=max_slip if moving_with_grip else None,
                slip_deg=max_turn if moving_with_grip else None, wrist_peak_above_tare_N=peak,
                wall_clearance_mm=min_wall, visible_boxes=view,first_outside_microscope=first_outside)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session', type=Path)
    parser.add_argument('--episode', type=int, default=0)
    args = parser.parse_args()
    entry = json.loads((args.session/'session.json').read_text())['episodes'][args.episode]
    result = audit(args.session/entry['directory'], entry['dataContract']['microscope']['config'])
    print(json.dumps(result, indent=2, allow_nan=False))
    raise SystemExit(int(bool(result['fail_reasons'])))
