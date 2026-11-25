"""Check seeded WLT placements after gravity settling. No part pose is sent to the recorder."""
from pathlib import Path
import json
import sys


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'isaacsim_tools'))


def main():
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from micromani_collect_isaac import apply_control_action, get_dof_names
    from micromani_lerobot_schema import ARTICULATION_ROOT, DEFAULT_HOME_ACTION
    from micromani_motion import drive_targets
    from micromani_lerobot_schema import STAGE_PATH
    from micromani_error_injection import load_config
    from micromani_tray_reset import TrayReset

    stage_path = Path(STAGE_PATH)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(stage_path))
    for _ in range(60):
        app.update()
    tray = TrayReset(ctx.get_stage(), stage_path.with_name('placement.json'), load_config()['grasp_pose_offset'])
    world = World(stage_units_in_meters=1., physics_dt=1/960, rendering_dt=1/30)
    world.reset()
    robot = Articulation(ARTICULATION_ROOT)
    robot.initialize()
    indices = {name:i for i,name in enumerate(get_dof_names(robot))}
    apply_control_action(robot,indices,DEFAULT_HOME_ACTION)
    drive_targets(robot,indices,DEFAULT_HOME_ACTION)
    tray.bind()
    rows = []
    def settle():
        for _ in range(960):
            world.step(render=False)
    for seed in (0, 1):
        placement = tray.apply(seed)
        settle()
        checks = tray.verify(placement, settle)
        rows.extend({**row, 'seed':seed, 'centered':row['path'] in placement['centered_after_settling']} for row in checks)
    output = Path(sys.argv[1])
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(rows, indent=2))
    print(f'{sum(row["ok"] for row in rows)} / {len(rows)} pocket checks passed', flush=True)
    if not all(row['ok'] for row in rows):
        raise RuntimeError(f'see per-part results in {output}')


if __name__ == '__main__':
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True})
    try:
        main()
    except Exception:
        app._app.post_quit(1)
        raise
    finally:
        app.close()
