# WLT-000 machined tray scene (2026-11-23)

The resin `OperationTable` is replaced by the machined tray of drawings WLT-000..004 and all 33 part pockets are filled.
The project default is recorded in `config/default_stage.txt`. The WLT scene composes `outputs/sync_supply/layout.usda` and its base layers. On kj-ubuntu, choose **Isaac Sim — MicroMani WLT** in Applications to open it. The recorder uses the same project default. The published assembly video and its report describe the earlier supply layout.

| Item | Path |
|---|---|
| Scene to open | `outputs/wlt_tray_20261123/layout.usda` |
| Tray + frame (static, triangle-mesh collision) | `outputs/wlt_tray_20261123/wlt_tray.usd` |
| New part assets (dynamic, SDF collision) | `outputs/wlt_tray_20261123/parts/*.usd` |
| Pocket -> prim manifest, masses, mesh stats | `outputs/wlt_tray_20261123/placement.json` |
| Headless check (clearance, 1 s drop test, renders) | `outputs/wlt_tray_20261123/verify/` |
| Build / check scripts | `isaacsim_tools/build_wlt_tray.py`, `isaacsim_tools/verify_wlt_tray.py` |

Rebuild: `~/.venvs/micromani-cad/bin/python isaacsim_tools/build_wlt_tray.py` (cadquery, usd-core, trimesh, triangle, shapely).
Check: `/home/nkj/isaacsim-5.1.0/python.sh isaacsim_tools/verify_wlt_tray.py` (about 4 min).

## Placement

- Tray centre at world (0, -93) mm, tray top at z = 198 mm, base bottom on the breadboard top (z = 10 mm).
  The prim path stays `/World/OperationTable` (explicit reference swap), so `PlatformClearance` and step-rate logic keep working.
- `/World/TableParts`:
  - `gold_cavity_1..3` (existing asset, OD 2.700 = L2) -> J2 pockets; `gold_L1_1..3`, `gold_L3_1..3` (OD 2.670 / 2.710) -> J1 / J3.
  - `peg_L{1,2,3}_{1..3}` (3.950 / 3.980 / 3.990 square, 5 long) -> F1..F3.
  - `ring_L{1,2,3}_{1..3}` (ID 3.250 / 3.220 / 3.210, OD 3.8) -> H1..H3, side holes on the 45 deg tick marks.
  - `block_1..3` (FK-002) -> K; `sleeve_1..3` (existing asset) -> T, flange underside on the tray top.
  - HZ / KZ assembly seats are empty. Every part starts 10 um above its pocket floor.

## Modelling notes

- New parts: steel 9Cr18Mo (7700 kg/m^3, mu 0.6 / 0.45) and brass for gold L1/L3 (same as `gold_cavity`); estimates, not measured.
- PhysX samples the static tray triangles against the parts' SDFs, so the up-facing faces of the tray plate are re-meshed
  (~0.5 mm triangles). With the raw CAD tessellation the sleeve flanges sank 0.15 mm and tilted 6 deg.
- Part meshes are subdivided to <= 0.3 mm edges for SDF contact sampling (fingers use 0.5 mm).
- Engraved L1..L3 text is not modelled; the 0.05 mm tick marks and random-zone frame are.

## Check result (verify/report.json)

- Home pose clearance vs tray: ok.
- 1 s drop test, 33 bodies: max lateral drift 28 um, max tilt 0.14 deg, all bodies stay in their pockets.
- The global camera (vertical_layout pose) shows the tray in its lower-right corner; the right block column is at the image edge.
