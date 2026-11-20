"""Choose physics precision from robot clearance and public finger contact only."""
import math

def select_physics_hz(finger_min_z, contacts, gripper_moving, precision_hz=960, free_hz=120, table_top=.2):
    if gripper_moving or not math.isfinite(finger_min_z) or finger_min_z <= table_top + .015:
        return precision_hz
    if len(contacts) == 4 and all(0 <= force <= .0001 for force in contacts):
        return free_hz
    return precision_hz
