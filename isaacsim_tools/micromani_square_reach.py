"""Nominal pickup solution for a square part within the robot travel limits."""
import numpy as np
from micromani_lerobot_schema import CONTROL_ORDER, DEFAULT_HOME_ACTION, JOINT_LIMITS
from micromani_robot_calibration import tcp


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
