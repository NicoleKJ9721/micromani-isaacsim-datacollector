"""Check symmetric opening, closing, unloaded contact and speed in the active assembly."""
import json
import os
import sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd() / 'isaacsim_tools'))
from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
try:
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from micromani_lerobot_schema import ARTICULATION_ROOT, DEFAULT_HOME_ACTION, GRIPPER_MAP
    from micromani_motion import JointMotion, drive_targets
    from micromani_clearance import PlatformClearance
    from micromani_grip_sensing import create_finger_sensors, read_grip_sensors
    from micromani_collect_isaac import get_dof_names, apply_control_action, get_control_state

    ctx = omni.usd.get_context()
    stage = Path(os.environ.get('STAGE', 'outputs/assembly_physics/micromani_assembly.usda')).resolve()
    assert ctx.open_stage(str(stage)) is not False
    for _ in range(30):
        app.update()
    dt = 1 / 960
    world = World(stage_units_in_meters=1., physics_dt=dt, rendering_dt=1/30)
    sensors = create_finger_sensors(dt=1/30)
    world.reset()
    for sensor in sensors.values():
        sensor.initialize()
    robot = Articulation(ARTICULATION_ROOT)
    robot.initialize()
    names = get_dof_names(robot)
    idx = {n:i for i,n in enumerate(names)}
    finger_idx = [idx[n] for side in GRIPPER_MAP.values() for n in side]
    q = list(DEFAULT_HOME_ACTION)
    q[6] = q[13] = 0.
    apply_control_action(robot, idx, q)
    for _ in range(100):
        drive_targets(robot, idx, q)
        world.step(render=False)
    guard = PlatformClearance.from_stage(ctx.get_stage())
    motion = JointMotion(q, guard)
    rows = []
    for opening in (26., 0.):
        q[6] = q[13] = opening / 2000
        motion.submit(q)
        samples = []
        for step in range(int((motion.duration + 2.1)/dt)):
            pos = get_control_state(robot, names)
            drive_targets(robot, idx, motion.step(dt,pos))
            world.step(render=False)
            raw = np.asarray(robot.get_joint_positions()).ravel()[finger_idx]
            samples.append(raw.copy() * 1000)
            if motion.status not in ('moving','settling'):
                break
        sample = np.asarray(samples)
        delta_v = np.diff(sample.reshape(-1,2,2).sum(axis=2),axis=0)/dt
        contact = read_grip_sensors(sensors)
        row = dict(command_opening_mm=opening, status=motion.status,
                   duration_reference_s=motion.duration, reached_s=(step+1)*dt,
                   finger_positions_mm=sample[-1].tolist(),
                   peak_aperture_speed_mm_s=np.abs(delta_v).max(axis=0).tolist(),
                   free_contact=contact)
        print('JAWS26', row,flush=True)
        assert motion.status=='reached' and np.allclose(sample[-1],opening/2,atol=.005),row
        assert np.max(np.abs(delta_v)) < 104 * 1.02,row
        rows.append(row)
    out=Path(os.environ.get('OUT','outputs/hardware_reference_26mm/motion'))
    out.mkdir(exist_ok=True,parents=True)
    (out/'jaws26.json').write_text(json.dumps(rows,indent=2))
except BaseException:
    import traceback
    traceback.print_exc()
    app._app.post_quit(1)
    raise
finally:
    app.close()
