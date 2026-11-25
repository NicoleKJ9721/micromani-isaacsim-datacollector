"""Numerical helpers for the simulator contact audit; all quantities are SI."""
import math
import numpy as np


def axial_force(position_error, velocity_error, stiffness, damping, limit):
    return max(-limit, min(limit, stiffness * position_error + damping * velocity_error))


def tip_and_tilt(position, quaternion, initial_quaternion, tip_offset):
    def rotate(q, v):
        q = np.asarray(q, dtype=float)
        q /= np.linalg.norm(q)
        cross = 2 * np.cross(q[1:], v)
        return v + q[0] * cross + np.cross(q[1:], cross)

    initial_inverse = np.asarray(initial_quaternion, dtype=float) * [1, -1, -1, -1]
    local_axis = rotate(initial_inverse, np.array([0., 0., 1.]))
    axis = rotate(quaternion, local_axis)
    return np.asarray(position) + tip_offset * axis, math.degrees(math.acos(np.clip(axis[2], -1, 1)))
