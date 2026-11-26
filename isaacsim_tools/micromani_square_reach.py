"""Nominal pickup solution for a square part within the robot travel limits."""
import numpy as np
from micromani_lerobot_schema import CONTROL_ORDER, DEFAULT_HOME_ACTION, JOINT_LIMITS
from micromani_robot_calibration import frames, tcp


def square_pick_heights(tray_top_m, edge_height_mm):
    """World Z for the start of slow descent, closed grip, and 3 mm lift."""
    if not 2.0 <= edge_height_mm <= 2.8:
        raise ValueError('square pickup lower-edge target must be 2.0 to 2.8 mm above the tray')
    pick = tray_top_m + edge_height_mm * .001
    return pick + .0003, pick, pick + .003


def square_transit_height(bounds, body_z, local_up, held, tray_top):
    """Clear the tray and all other stock by 3 mm during horizontal square transport."""
    centers = bounds.mean(axis=1)
    half_sizes = (bounds[:, 1] - bounds[:, 0]) / 2
    center_z = np.sum(local_up * centers, axis=1)
    radius_z = np.sum(np.abs(local_up) * half_sizes, axis=1)
    tops = body_z + center_z + radius_z
    obstacle = max(tray_top, np.delete(tops, held).max())
    below_origin = max(0., radius_z[held] - center_z[held])
    # Bound a 0.1 mm grip shift and a 1 degree rotation about any contact on the pin.
    diameter = np.linalg.norm(2 * half_sizes[held])
    allowance = .0001 + 2 * diameter * np.sin(np.deg2rad(.5))
    return dict(peg_origin_m=float(obstacle + .003 + allowance + below_origin),
                highest_obstacle_m=float(obstacle), motion_allowance_m=float(allowance))


def pickup(base, site, yaw_deg, side, allow_offset):
    index = 0 if side == 'left' else 7
    lo, hi = np.asarray([JOINT_LIMITS[k] for k in CONTROL_ORDER[index:index + 3]]).T
    q = np.array(DEFAULT_HOME_ACTION)
    q[index + 4:index + 7] = [np.deg2rad(yaw_deg), -np.pi / 2, .0031]
    def center(a):
        return (base @ tcp(a, side))[:3, 3]
    jac = np.column_stack([(center(q + np.eye(14)[index + i] * .0001) - center(q)) / .0001 for i in range(3)])
    best = None
    for tilt in ([0., -.5, .5, -1., 1., -1.5, 1.5, -1.85, 1.85] if allow_offset else [0.]):
        candidate = q.copy()
        candidate[index + 5] += np.radians(tilt)
        exact = candidate[index:index + 3] + np.linalg.solve(jac, site - center(candidate))
        clipped = np.clip(exact, lo, hi)
        offset = jac @ (clipped - exact)
        if abs(offset[2]) > 1e-7 or np.linalg.norm(offset[:2]) > (.002 if allow_offset else 1e-7):
            continue
        planned = site + offset
        candidate[index:index + 3] = clipped
        residual = np.linalg.norm(center(candidate) - planned)
        rank = (np.linalg.norm(offset) * 1000 + abs(tilt) * .3)
        if best is None or rank < best[0]:
            best = rank, dict(action=candidate.tolist(), target_m=planned.tolist(),
                              center_offset_mm=(offset * 1000).tolist(), tilt_deg=tilt,
                              fk_residual_um=float(residual * 1e6))
    return best[1] if best else None


def plan_square_pickup(base, site, stock_yaw_deg, *, width_mm=None):
    """Use the measured square width to center a rail-limited grasp inside the open jaws."""
    yaws = [stock_yaw_deg * fraction for fraction in (1., .75, .5, .25, 0.)]
    yaws.extend(stock_yaw_deg + offset for offset in (-.5, .5, -.95, .95))
    best = None
    for yaw in dict.fromkeys(yaws):
        mismatch = abs(yaw - stock_yaw_deg)
        if mismatch > 1.:
            continue
        solution = pickup(base, site, yaw, 'left', True)
        if solution is None:
            continue
        rank = (np.linalg.norm(solution['center_offset_mm']) + .3 * abs(solution['tilt_deg']), mismatch)
        if best is None or rank < best[0]:
            solution.update(stock_yaw_deg=stock_yaw_deg, planned_yaw_deg=yaw)
            best = rank, solution
            if rank == (0., 0.):
                break
    solution = best[1] if best else None
    centered = solution if solution and np.linalg.norm(solution['center_offset_mm']) < 1e-7 else None
    # Leave angular margin for pin deflection during loaded travel.
    if width_mm is None or (centered and abs(centered['tilt_deg']) <= 1.55):
        return solution

    # Leave X travel for drive error on descent. The tested finger tilt stays below 2 degrees.
    action = np.array(DEFAULT_HOME_ACTION)
    action[5:7] = [np.deg2rad(-91.55), .0031]
    def center(q):
        return (base @ tcp(q, 'left'))[:3, 3]

    jac = np.column_stack([(center(action + delta * 1e-5) - center(action)) / 1e-5
                           for delta in np.eye(14)[:3]])
    def required_rails(yaw):
        q = action.copy()
        q[4] = np.deg2rad(yaw)
        return q[:3] + np.linalg.solve(jac, site - center(q))

    low, high = np.array([JOINT_LIMITS[name] for name in CONTROL_ORDER[:3]]).T
    margin = low[0] + .0002
    yaw = stock_yaw_deg
    if required_rails(yaw)[0] < margin:
        lower_yaw = np.rad2deg(JOINT_LIMITS[CONTROL_ORDER[4]][0])
        if required_rails(lower_yaw)[0] < margin:
            return centered
        while yaw - lower_yaw > 1e-8:
            middle = (lower_yaw + yaw) / 2
            if required_rails(middle)[0] >= margin:
                lower_yaw = middle
            else:
                yaw = middle
        yaw = lower_yaw
    error = np.deg2rad(abs(yaw - stock_yaw_deg))
    projected_width = width_mm * (np.cos(error) + np.sin(error))
    if projected_width >= 2000 * pick_half_opening_m(width_mm, 0.):
        return centered
    action[:3] = required_rails(yaw)
    if np.any(action[:3] < low) or np.any(action[:3] > high):
        return centered
    action[4] = np.deg2rad(yaw)
    return dict(action=action.tolist(), target_m=site.tolist(), center_offset_mm=[0., 0., 0.],
                tilt_deg=-1.55, fk_residual_um=float(np.linalg.norm(center(action) - site) * 1e6),
                stock_yaw_deg=stock_yaw_deg, planned_yaw_deg=yaw)


def jaw_offset_xy_mm(base, action, signed_mm):
    """Offset a pick across the jaws along their physical travel in the tray plane."""
    opened=np.array(action,copy=True)
    opened[6]+=.0001
    finger='link_finger1_left'
    delta=frames(opened)[finger][:3,3]-frames(action)[finger][:3,3]
    direction=(base[:3,:3]@delta)[:2]
    return signed_mm*direction/np.linalg.norm(direction)


def pick_half_opening_m(width_mm, lateral_offset_mm):
    """The drawing calls for 4.2 mm full gap on a centered descent."""
    if lateral_offset_mm == 0.:
        return .0021
    # Leave 120 µm on the near side of the deliberately displaced stock.
    return (width_mm / 2 + abs(lateral_offset_mm) + .12) * .001


def reachable_pick_offset(base, pick_action, signed_mm, jac):
    """Keep the scheduled offset across the jaws and select a side within linear travel."""
    offset = jaw_offset_xy_mm(base, pick_action, signed_mm)
    delta = np.linalg.solve(jac, np.r_[offset * .001, 0.])
    low, high = np.array([JOINT_LIMITS[name] for name in CONTROL_ORDER[:3]]).T
    for sign in (1., -1.):
        target = pick_action[:3] + sign * delta
        if np.all((low <= target) & (target <= high)):
            return sign * offset
    raise ValueError('neither side of the scheduled square pick offset is within travel')


def square_alignment_target(measured, base, peg_pose, block_pose):
    """Reorient the held square peg onto the closest equivalent square-bore frame at fixed peg position."""
    from micromani_home_geometry import rot

    measured = np.asarray(measured, dtype=float)
    joint = measured.copy()
    original_tcp = base @ tcp(measured,'left')
    peg_in_tcp = np.linalg.solve(original_tcp,peg_pose)
    choices = [block_pose[:3,:3] @ rot([0,0,1],np.deg2rad(angle))
               for angle in (0,90,180,270)]
    desired = min(choices,key=lambda r:np.linalg.norm(r - peg_pose[:3,:3]))

    def rotation_error(rotary):
        joint[3:6] = rotary
        candidate = base[:3,:3] @ tcp(joint,'left')[:3,:3] @ peg_in_tcp[:3,:3]
        return (candidate-desired).ravel()

    bounds = np.asarray([JOINT_LIMITS[k] for k in CONTROL_ORDER[3:6]]).T
    wrist = measured[3:6].copy()
    for _ in range(8):
        residual = rotation_error(wrist)
        if np.linalg.norm(residual) < 1e-9:
            break
        jacobian = np.column_stack([(rotation_error(wrist + step*1e-5)-residual)/1e-5 for step in np.eye(3)])
        update = np.linalg.lstsq(jacobian,-residual,rcond=None)[0]
        wrist = np.clip(wrist+update,*bounds)
    if np.linalg.norm(rotation_error(wrist)) > 1e-6:
        raise ValueError('square orientation outside wrist travel')
    joint[3:6] = wrist

    def part_origin(action):
        return (base @ tcp(action,'left') @ peg_in_tcp)[:3,3]
    center = part_origin(joint)
    jac = np.column_stack([(part_origin(joint + np.eye(14)[i]*.0001)-center)/.0001 for i in range(3)])
    joint[:3] += np.linalg.solve(jac,peg_pose[:3,3]-center)
    for index in range(6):
        lo, hi = JOINT_LIMITS[CONTROL_ORDER[index]]
        if not lo <= joint[index] <= hi:
            raise ValueError(f'{CONTROL_ORDER[index]} outside travel during square alignment')
    return joint
