"""Offline contact-physics QA (privileged fixture, never exposed to the agent).

金腔 L1/L2/L3（外径 2.670/2.700/2.710）插入套筒孔 Ø2.72，径向间隙 25/10/5 μm。
每档 × 物理频率 × 起始偏心：同轴、半个间隙、两倍间隙。金腔沿轴线以恒定 2 mm/s 下压
姿态锁定（模拟夹爪夹持：角速度置零、转角定期拉回），横向自由（模拟夹持柔顺），记录端面中心深度和横向越界代理量。
判据：同轴与半间隙必须插入 ≥1 mm；检查端面中心横向越界代理量；该值不能测出网格表面穿透。
两倍间隙只记录结果（挡在孔口 / 被边缘接触横向推入），不作判据：横向自由时边缘接触会把零件推正，
这与实物锐边的行为是否一致，要用实机数据判断。
输出 MICROMANI_QA_OUTPUT/outputs/assembly/insertion_levels.json。
"""
from pathlib import Path
import json
import math
import os
import sys
ROOT = Path(__file__).resolve().parents[2]
QA = Path(os.environ.get('MICROMANI_QA_OUTPUT', str(ROOT / 'outputs/physics_qa')))
RATES = [int(v) for v in os.environ.get('RATES', '960,1920,3840').split(',')]
# OFFSETS 以径向间隙为单位；ROTATION=free 时姿态不锁定（考察边缘接触倾斜）；POS_ITERS 覆盖金腔求解迭代数。
OFFSETS = [float(v) for v in os.environ.get('OFFSETS', '0,0.5,2').split(',')]
FREE_ROTATION = os.environ.get('ROTATION', 'locked') == 'free'
if FREE_ROTATION:
    # Required test inputs: never infer a real gripper's force or compliance from a passing trial.
    STIFFNESS, DAMPING, FORCE_LIMIT = (float(os.environ[k]) for k in
                                      ('QA_STIFFNESS_N_M', 'QA_DAMPING_NS_M', 'QA_FORCE_LIMIT_N'))
    if not all(math.isfinite(v) and v > 0 for v in (STIFFNESS, DAMPING, FORCE_LIMIT)):
        raise ValueError('provide finite positive synthetic or measured fixture parameters')
from contact_fixture import axial_force, tip_and_tilt
POS_ITERS = int(os.environ.get('POS_ITERS', '0'))
HOLE_D = 2.72e-3
LEVELS = {'L1': ('gold_L1_1', 2.670e-3), 'L2': ('gold_cavity_1', 2.700e-3), 'L3': ('gold_L3_1', 2.710e-3)}
SPEED = 2e-3
SLEEVE_TOP = 1.5e-3
(QA / 'work').mkdir(parents=True, exist_ok=True)
(QA / 'outputs/assembly').mkdir(parents=True, exist_ok=True)
from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
try:
    import numpy as np
    import omni.usd
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema, Gf
    from isaacsim.core.api import World
    from isaacsim.core.prims import RigidPrim
    sys.path.insert(0, str(ROOT / 'isaacsim_tools'))
    from micromani_lerobot_schema import STAGE_PATH
    flat = Usd.Stage.Open(STAGE_PATH).Flatten()
    results = []

    def fixture(level):
        name, _ = LEVELS[level]
        # 每档用拍平层的独立副本；直接打开同一层会把上一档删掉的零件带过来。
        layer = Sdf.Layer.CreateAnonymous('.usda'); layer.TransferContent(flat)
        stage = Usd.Stage.Open(layer)
        for p in list(stage.GetPseudoRoot().GetChildren()):
            if p.GetName() != 'World': stage.RemovePrim(p.GetPath())
        for p in list(stage.GetPrimAtPath('/World').GetChildren()):
            if p.GetName() not in ('TableParts', 'PhysicsMaterials', 'Looks'): stage.RemovePrim(p.GetPath())
        for p in list(stage.GetPrimAtPath('/World/TableParts').GetChildren()):
            if p.GetName() not in (name, 'sleeve_1'): stage.RemovePrim(p.GetPath())
        sleeve = stage.GetPrimAtPath('/World/TableParts/sleeve_1'); gold = stage.GetPrimAtPath(f'/World/TableParts/{name}')
        UsdPhysics.RigidBodyAPI(sleeve).CreateKinematicEnabledAttr(True)
        if POS_ITERS:
            PhysxSchema.PhysxRigidBodyAPI.Apply(gold).CreateSolverPositionIterationCountAttr().Set(POS_ITERS)
        # 旧金腔资产轴线沿局部 X、原点在开口端；新 L1/L3 资产轴线沿局部 Z、原点在封底端。
        legacy = name == 'gold_cavity_1'
        orient = Gf.Quatf(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90).GetQuat()) if legacy else Gf.Quatf(1)
        for p, pos, q in [(sleeve, (0, 0, 0), Gf.Quatf(1)), (gold, (0, 0, .01), orient)]:
            xf = UsdGeom.Xformable(p); xf.ClearXformOpOrder(); xf.AddTranslateOp().Set(Gf.Vec3d(*pos)); xf.AddOrientOp().Set(q)
        scene = UsdPhysics.Scene.Define(stage, '/physicsScene'); scene.CreateGravityMagnitudeAttr(0.)
        ph = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim()); ph.CreateEnableGPUDynamicsAttr(True)
        ph.CreateBroadphaseTypeAttr('GPU'); ph.CreateSolverTypeAttr('TGS')
        path = QA / f'work/insertion_{level}.usda'; stage.Export(str(path))
        # 封底端（插入端）相对原点的轴向位置：旧资产原点在开口端，封底在下方 2.49 mm。
        return path, name, orient, (-2.492e-3 if legacy else 0.)

    selected = os.environ.get('LEVELS', ','.join(LEVELS)).split(',')
    for level in selected:
        path, name, orient, tip = fixture(level)
        radial = (HOLE_D - LEVELS[level][1]) / 2
        for rate in RATES:
            omni.usd.get_context().open_stage(str(path))
            for _ in range(5): app.update()
            world = World(stage_units_in_meters=1., physics_dt=1 / rate, rendering_dt=1 / 30)
            world.get_physics_context().set_gravity(0.); world.reset()
            body = RigidPrim(f'/World/TableParts/{name}'); body.initialize()
            q = np.array([[orient.GetReal(), *orient.GetImaginary()]], np.float32)
            for offset in [k * radial for k in OFFSETS]:
                start_z = SLEEVE_TOP + 2e-4 - tip
                body.set_world_poses(positions=np.array([[offset, 0, start_z]], np.float32), orientations=q)
                body.set_velocities(np.zeros((1, 6), np.float32))
                steps = int(rate * 1.6); pen = -1.; tilt = 0.; depth = 0.
                peak_force = 0.
                pos = np.array([[offset, 0., start_z]])
                for i in range(steps):
                    v = body.get_velocities()[0].copy()
                    if FREE_ROTATION:
                        reference_z = start_z - (i + 1) * SPEED / rate
                        force = axial_force(reference_z - pos[0,2], -SPEED - v[2], STIFFNESS, DAMPING, FORCE_LIMIT)
                        body.apply_forces(np.array([[0., 0., force]], np.float32), is_global=True)
                        peak_force = max(peak_force, abs(force))
                    else:
                        v[2] = -SPEED
                        v[3:] = 0.
                        body.set_velocities(v[None].astype(np.float32))
                    world.step(render=False)
                    pos, quat = body.get_world_poses()
                    if i % 8 == 0 and not FREE_ROTATION:
                        body.set_world_poses(positions=pos, orientations=q)
                    point, angle = tip_and_tilt(pos[0], quat[0], q[0], tip)
                    depth = max(depth, SLEEVE_TOP - point[2])
                    tilt = max(tilt, angle)
                    if point[2] < SLEEVE_TOP - 1e-4:
                        pen = max(pen, math.hypot(point[0], point[1]) - radial)
                expect_insert = offset <= radial
                inserted = bool(depth >= 1e-3)
                ok = (inserted or not expect_insert) and pen <= 2e-6 and tilt <= 1.
                results.append(dict(level=level, physics_hz=rate, rotation='free' if FREE_ROTATION else 'locked', pos_iters=POS_ITERS or None, radial_clearance_um=radial * 1e6, offset_um=offset * 1e6,
                                    depth_mm=depth * 1e3, max_tip_center_excess_um=None if pen < -0.5 else max(0., pen) * 1e6,
                                    actual_surface_penetration_verified=False,
                                    drive=dict(type="bounded_axial_spring" if FREE_ROTATION else "prescribed_velocity",
                                               peak_commanded_force_N=peak_force if FREE_ROTATION else None,
                                               force_limit_N=FORCE_LIMIT if FREE_ROTATION else None,
                                               stiffness_N_m=STIFFNESS if FREE_ROTATION else None,
                                               damping_Ns_m=DAMPING if FREE_ROTATION else None),
                                    max_tilt_deg=tilt, expected_insert=expect_insert, inserted=inserted, ok=ok))
                print('CASE', json.dumps(results[-1]), flush=True)
            world.clear_instance()
    (QA / f"outputs/assembly/insertion_levels_{'_'.join(selected)}_{'free' if FREE_ROTATION else 'locked'}{POS_ITERS or ''}.json").write_text(json.dumps(results, indent=2))
    if any(not row['ok'] for row in results):
        raise RuntimeError('contact QA failed; per-case results have been saved')
except Exception:
    import traceback
    traceback.print_exc()
    app._app.post_quit(1)
    raise
finally:
    app.close()
