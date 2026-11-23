"""Headless check of outputs/wlt_tray_20261123/layout.usda.

1. Robot-vs-tray clearance at the home pose (PlatformClearance, same as the controllers).
2. Drop test: 1.0 s of physics at 960 Hz with the arms holding home; every TableParts body must stay in its pocket.
3. Renders: the three platform cameras plus two preview cameras (overview, top view of the tray).
Run from the repository root:  /home/nkj/isaacsim-5.1.0/python.sh isaacsim_tools/verify_wlt_tray.py
"""
from pathlib import Path
import sys, json, math
import numpy as np
root = Path.cwd(); sys.path.insert(0, str(root / 'isaacsim_tools'))
from isaacsim import SimulationApp
app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting'})
try:
    import omni.usd
    from PIL import Image
    from pxr import Usd, UsdGeom, UsdPhysics, Gf, Sdf
    from isaacsim.core.api import World
    from isaacsim.core.prims import Articulation
    from isaacsim.sensors.camera import Camera
    from micromani_lerobot_schema import ARTICULATION_ROOT, CAMERA_SPECS, DEFAULT_HOME_ACTION
    from micromani_collect_isaac import apply_control_action, get_dof_names, as_uint8_rgb
    out = root / 'outputs/wlt_tray_20261123/verify'; out.mkdir(parents=True, exist_ok=True)
    ctx = omni.usd.get_context(); assert ctx.open_stage(str(root / 'outputs/wlt_tray_20261123/layout.usda'))
    stage = ctx.get_stage(); stage.SetEditTarget(stage.GetSessionLayer())
    report = {'stage': 'outputs/wlt_tray_20261123/layout.usda'}
    tray = stage.GetPrimAtPath('/World/OperationTable')
    report['tray_children'] = [c.GetName() for c in tray.GetChildren()]
    bb = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default']).ComputeWorldBound(tray).ComputeAlignedRange()
    report['tray_world_bounds_m'] = [list(bb.GetMin()), list(bb.GetMax())]
    # preview cameras (session layer only)
    def look_cam(path, eye, target, focal):
        cam = UsdGeom.Camera.Define(stage, path); cam.CreateFocalLengthAttr(focal); cam.CreateHorizontalApertureAttr(20.955)
        cam.CreateVerticalApertureAttr(20.955 * 3 / 4); cam.CreateClippingRangeAttr(Gf.Vec2f(0.005, 10.0))
        m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
        UsdGeom.Xformable(cam).AddTransformOp().Set(m)
    look_cam('/World/WLTPreview/overview', (0.30, -0.48, 0.42), (0.0, -0.093, 0.12), 16.0)
    look_cam('/World/WLTPreview/top', (0.0, -0.105, 0.43), (0.0, -0.093, 0.198), 35.0)
    world = World(stage_units_in_meters=1., physics_dt=1 / 960, rendering_dt=1 / 30)
    world.reset()
    robot = Articulation(ARTICULATION_ROOT); robot.initialize()
    names = get_dof_names(robot); idx = {n: i for i, n in enumerate(names)}
    q = np.array(DEFAULT_HOME_ACTION); apply_control_action(robot, idx, q)
    try:
        from micromani_clearance import PlatformClearance
        PlatformClearance.from_stage(stage).check(q, q); report['home_clearance'] = 'ok'
    except Exception as e:
        report['home_clearance'] = f'FAILED: {type(e).__name__}: {e}'
    parts = [p for p in stage.GetPrimAtPath('/World/TableParts').GetChildren() if p.HasAPI(UsdPhysics.RigidBodyAPI)]
    xc = UsdGeom.XformCache()
    def poses():
        xc.Clear(); return {str(p.GetPath()): np.asarray(xc.GetLocalToWorldTransform(p)).T for p in parts}
    start = poses()
    from omni.physx import get_physx_simulation_interface
    for _ in range(960): world.step(render=False)
    end = {}
    import omni.physx
    from isaacsim.core.prims import RigidPrim
    rp = RigidPrim([str(p.GetPath()) for p in parts]); rp.initialize() if hasattr(rp, 'initialize') else None
    pos, quat = rp.get_world_poses()
    rows = []
    for i, p in enumerate(parts):
        s0 = start[str(p.GetPath())]; p0 = s0[:3, 3]; z0 = s0[:3, 2]
        w, x, y, z = [float(v) for v in quat[i]]
        R = np.array(Gf.Matrix3d(Gf.Rotation(Gf.Quatd(w, Gf.Vec3d(x, y, z)))).GetTranspose())
        tilt = math.degrees(math.acos(max(-1, min(1, float(np.dot(R[:3, 2], z0))))))
        d = np.asarray(pos[i]) - p0
        rows.append(dict(prim=str(p.GetPath()), dxy_um=float(np.hypot(d[0], d[1]) * 1e6), dz_um=float(d[2] * 1e6), tilt_deg=tilt))
    report['drop_test_1s'] = dict(parts=len(rows), max_dxy_um=max(r['dxy_um'] for r in rows), min_dz_um=min(r['dz_um'] for r in rows),
                                  max_dz_um=max(r['dz_um'] for r in rows), max_tilt_deg=max(r['tilt_deg'] for r in rows), rows=rows)
    cams = {}
    for n, cfg in CAMERA_SPECS.items(): cams[n] = cfg['prim_path']
    cams['overview'] = '/World/WLTPreview/overview'; cams['top'] = '/World/WLTPreview/top'
    sensors = {}
    for n, path in cams.items():
        res = (1280, 960) if n in ('overview', 'top') else (640, 480)
        c = Camera(prim_path=path, resolution=res, frequency=30); c.initialize(); sensors[n] = c
    for _ in range(40): world.step(render=True)
    for n, c in sensors.items():
        Image.fromarray(as_uint8_rgb(c.get_current_frame()['rgb'])).save(out / f'{n}.png')
    report['images'] = sorted(p.name for p in out.glob('*.png'))
    (out / 'report.json').write_text(json.dumps(report, indent=2))
    print('REPORT', json.dumps({k: v for k, v in report.items() if k != 'drop_test_1s'}, indent=1))
    print('DROP', json.dumps({k: v for k, v in report['drop_test_1s'].items() if k != 'rows'}))
finally:
    app.close()
