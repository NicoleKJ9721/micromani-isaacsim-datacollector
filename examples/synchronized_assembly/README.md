# Synchronized pickup and horizontal insertion

The left V-gripper holds the gold cavity and the right V-gripper holds the sleeve. The controller uses joint commands, calibrated camera geometry and the nominal grasp offsets to locate the search regions. Both wrist images refine the centers under a horizontal-axis assumption. During insertion, the controller tracks relative travel in three RGB views and monitors both wrist wrenches and all four fingertip contacts.

Run from the project root with the equipped tabletop and dynamic assembly layers available as described in [Assembly physics](../../docs/ASSEMBLY_PHYSICS.md). New runs load the [WLT tray with 33 parts](../../docs/WLT_TRAY_SCENE.md) by default. The published video was recorded with [the two-sided supply layer](../../outputs/sync_supply/layout.usda). It composes the vertical assembly scene with two initial stock placements. Generated base scenes must be present on the simulation host.

```sh
episode=outputs/table_sensor_only/new_sync_run
OUT="$episode" "$ISAACSIM_PYTHON" examples/synchronized_assembly/controller/pick_run.py
.venv-lerobot/bin/python examples/synchronized_assembly/audit_sync.py "$episode" &&
    .venv-lerobot/bin/python examples/synchronized_assembly/encode_sync.py "$episode"
```

Use an unused episode directory. The controller writes timestamped frames and sensor records. The audit checks camera timing, measured overlap of the two arms, sustained fingertip contacts and visually estimated insertion depth. Encoding produces `table_to_insertion.mp4`. The published recording has a [frame and sensor report](verified.json).
