#!/usr/bin/env python3
"""显微相机选位检查：把双臂摆到空中对插姿态，套筒在两指闭合后脱离上料支撑，
渲染各候选方位的显微图像，并沿整条装配轨迹计算显微镜机身与双臂的最小间距。

只读默认场景，不保存 USD。输出：<out>/report.json 和每个方位的 micro / micro_roi 图像。
"""
from __future__ import annotations
import argparse
import copy
import json
import math
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
TRAJ = ROOT / 'outputs/table_sensor_only/sync05/sensors.jsonl'


def parse_args():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', default=str(ROOT / 'outputs/microscope_check'))
    p.add_argument('--azimuths', help='candidate azimuths in degrees; defaults to the configured camera')
    p.add_argument('--body-radius-m', type=float, default=0.025, help='显微镜机身近似圆柱半径')
    p.add_argument('--body-length-m', type=float, default=0.25, help='物镜前端往后的机身长度')
    p.add_argument('--insert-depth-m', type=float, default=-0.001, help='金腔封底端插入套筒孔的深度；两件共轴摆在对准点上')
    p.add_argument('--target-shift-m', default=None, help='override optical target relative to TCP midpoint (x,y,z), metres')
    p.add_argument('--elevation', type=float, help='camera elevation override, degrees')
    return p.parse_args()


def trajectory():
    rows = [json.loads(l) for l in TRAJ.read_text().splitlines() if l.strip()]
    return [r['joints'] for r in rows], rows[-1]['joints']


def segment_distance(points, a, b):
    ab = b - a
    t = np.clip(((points - a) @ ab) / (ab @ ab), 0, 1)
    return np.linalg.norm(points - (a + t[:, None] * ab), axis=1)


def main():
    args = parse_args()
    out = Path(args.out); out.mkdir(parents=True, exist_ok=True)
    from isaacsim import SimulationApp
    app = SimulationApp({'headless': True, 'renderer': 'RaytracedLighting'})
    try:
        import omni.usd
        from pxr import Gf, UsdGeom, UsdPhysics
        from PIL import Image
        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation
        from isaacsim.sensors.camera import Camera
        from micromani_lerobot_schema import STAGE_PATH, ARTICULATION_ROOT
        from micromani_collect_isaac import get_dof_names, apply_control_action
        from micromani_motion import drive_targets
        from micromani_robot_calibration import frames, tcp
        from micromani_home_geometry import meshes
        from micromani_microscope import load_config, apply_to_stage
        import carb
        for setting in ('/exts/isaacsim.core.throttling/enable_async','/app/asyncRendering','/app/asyncRenderingLowLatency','/omni/replicator/asyncRendering'):
            carb.settings.get_settings().set(setting,False)
        ctx = omni.usd.get_context(); ctx.open_stage(STAGE_PATH)
        for _ in range(60): app.update()
        stage = ctx.get_stage()
        stage.SetEditTarget(stage.GetSessionLayer())
        base = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(stage.GetPrimAtPath('/micromanipulator/base_link'))).T
        traj, q = trajectory()
        tcps = {s: (base @ tcp(q, s))[:3, 3] for s in ('left', 'right')}
        fixture = (tcps['left'] + tcps['right']) / 2
        base_cfg = load_config()
        target = np.array(base_cfg['target_world_m']) if args.target_shift_m is None else fixture + np.array([float(v) for v in args.target_shift_m.split(',')])
        if args.elevation is not None: base_cfg['elevation_deg'] = args.elevation
        # 套筒小端（物料坐标 −Z）朝向对侧夹爪。
        tx = np.array([1., 0., 0.])
        parts = {'/World/TableParts/gold_cavity_1': (fixture + tx * (args.insert_depth_m - 2.492e-3), -90.),
                 '/World/TableParts/sleeve_1': (fixture + tx * 1.5e-3, 90.)}
        cache = UsdGeom.XformCache()
        for path, (pos, ang) in parts.items():
            prim = stage.GetPrimAtPath(path)
            is_sleeve = path.endswith('/sleeve_1')
            UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(not is_sleeve)
            if is_sleeve:
                from pxr import PhysxSchema
                PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
            # 零件在物料台上轴线竖直；在世界系里绕 Y 转 ±90° 使轴线沿 X，再平移到 TCP。
            m0 = cache.GetLocalToWorldTransform(prim); rot0 = Gf.Matrix4d(m0); rot0.SetTranslateOnly(Gf.Vec3d(0, 0, 0))
            world_m = rot0 * Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), ang)) * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*map(float, pos)))
            parent_inv = cache.GetLocalToWorldTransform(prim.GetParent()).GetInverse()
            x = UsdGeom.Xformable(prim); x.ClearXformOpOrder(); x.AddTransformOp().Set(world_m * parent_inv)
            if is_sleeve:
                from pxr import Usd
                for ch in Usd.PrimRange(prim):
                    if ch.HasAPI(UsdPhysics.CollisionAPI):
                        coll=PhysxSchema.PhysxCollisionAPI.Apply(ch)
                        coll.CreateContactOffsetAttr(6e-6)
                        coll.CreateRestOffsetAttr(2e-6)
                support=UsdPhysics.FixedJoint.Define(stage,'/World/MicroscopeLoadingSupport')
                support.CreateBody1Rel().SetTargets([prim.GetPath()])
                support.CreateLocalPos0Attr(Gf.Vec3f(*map(float,pos)))
                support.CreateLocalRot0Attr(Gf.Quatf(world_m.ExtractRotationQuat()))
                support.CreateLocalPos1Attr(Gf.Vec3f(0))
                support.CreateLocalRot1Attr(Gf.Quatf(1))
        from micromani_sleeve_grasp import split_sleeve_collision
        split_sleeve_collision(stage)
        base_cfg['target_world_m'] = [float(v) for v in target]
        world = World(stage_units_in_meters=1., physics_dt=1 / 1920, rendering_dt=1 / 30)
        cams = {}
        azimuths = [float(a) for a in args.azimuths.split(',')] if args.azimuths else [base_cfg['azimuth_deg']]
        for az in azimuths:
            cfg = copy.deepcopy(base_cfg); cfg['azimuth_deg'] = az
            tag = f'az{int(az):+d}'
            cfg['prim_paths'] = {'micro': f'/World/mcheck_{tag}'.replace('+', 'p').replace('-', 'm'),
                                 'micro_roi': f'/World/mcheck_{tag}_roi'.replace('+', 'p').replace('-', 'm')}
            geo = apply_to_stage(stage, cfg)
            cams[tag] = (cfg, geo)
        from micromani_grip_sensing import create_finger_sensors
        from isaacsim.core.prims import RigidPrim
        from micromani_sleeve_grasp import snapshot, contacts
        sensors = create_finger_sensors(dt=1/1920)
        world.reset()
        for sensor in sensors.values():
            sensor.initialize(); sensor.add_raw_contact_data_to_frame()
        sleeve = RigidPrim('/World/TableParts/sleeve_1', reset_xform_properties=False, prepare_contact_sensors=False)
        sleeve.initialize()
        sleeve.disable_gravities()
        robot = Articulation(ARTICULATION_ROOT); robot.initialize()
        names = get_dof_names(robot); idx = {n: i for i, n in enumerate(names)}
        q = list(q)
        flange_face = fixture[0] + .002
        q[7] -= flange_face - tcps['right'][0]
        q[8] += fixture[1] - tcps['right'][1]
        q[9] -= fixture[2] - tcps['right'][2]
        seated = q[7]
        q[7] = seated - .0006
        q[13] = .003
        apply_control_action(robot, idx, q); drive_targets(robot, idx, q)
        renders = {}
        for tag, (cfg, geo) in cams.items():
            for key in ('microscope', 'microscope_roi'):
                w, h = geo[key]['resolution']
                c = Camera(prim_path=geo[key]['prim_path'], resolution=(w, h), frequency=30)
                c.initialize(); c.add_rgb_to_frame(); renders[(tag, key)] = c
        tracking = [sleeve] + [RigidPrim('/micromanipulator/link_finger%d_right'%i, reset_xform_properties=False, prepare_contact_sensors=False) for i in (1,2)]
        for view in tracking[1:]: view.initialize()
        trace = []
        def record_pose():
            row=[]
            for view in tracking:
                pos,quat=view.get_world_poses()
                row.append([*pos[0],*quat[0]])
            trace.append(row)
        def tick():
            drive_targets(robot, idx, q)
            world.step(render=False)
            record_pose()
            if world.current_time_step_index % 64 == 0: world.render()
        # Close the V on the outer diameter first, then slide the fingertips to the flange.
        for _ in range(192):
            tick()
        approach = seated - 45e-6
        for step in range(256):
            q[7] = seated - .0006 + (.0006 - 45e-6) * (step + 1) / 256
            tick()
        opened = q[13]
        closed = .002286
        for step in range(320):
            q[13] = opened + (closed - opened) * (step + 1) / 320
            tick()
        for _ in range(128):
            tick()
        for step in range(256):
            q[7] = approach + (seated - approach) * (step + 1) / 256
            tick()
        for _ in range(64):
            tick()
        while round(float(world.current_time)*1920) % 64:
            tick()
        world.render()
        from micromani_record_session import synchronize_cameras
        def capture(tagname):
            cameras = {f'{tag}_{key}': cam for (tag,key),cam in renders.items()}
            dims = {name:(cam.get_resolution()[1],cam.get_resolution()[0],3) for name,cam in cameras.items()}
            frames = synchronize_cameras(world,cameras,shapes=dims)
            for name,(rgb,timestamp) in frames.items():
                Image.fromarray(rgb).save(out / f'{tagname}{name}.png')
            return {'physics_step':len(trace)-1,'time':float(world.current_time),'contacts':contacts()}
        on_support = capture('seating_')
        support.CreateJointEnabledAttr(False)
        sleeve.enable_gravities()
        for step in range(192):
            q[13] = closed - 6e-6 * (step + 1) / 192
            tick()
        for _ in range(384):
            tick()
        start = sleeve.get_world_poses()[0].copy()
        history = []
        for step in range(384):
            tick()
            if step % 64 == 63:
                history.append(contacts())
        while round(float(world.current_time) * 1920) % 64:
            tick()
        free_frame = capture('')
        snapshot(stage, out)
        np.save(out / 'poses.npy', np.asarray(trace))
        end = sleeve.get_world_poses()[0].copy()
        captured_joints = q.copy()
        q[13] = .005
        for _ in range(256):
            tick()
        drop = (end[0, 2] - sleeve.get_world_poses()[0][0, 2]) * 1000
        evidence = dict(seating=on_support, free=free_frame, history=history,
                        start=start.tolist(), end=end.tolist(), time=free_frame['time'],
                        release_drop_mm=float(drop), camera_elevation_deg=base_cfg['elevation_deg'],
                        camera_azimuths_deg=azimuths, physics_hz=1920)
        (out / 'grip.json').write_text(json.dumps(evidence))
        q = captured_joints
        # 机身与双臂（全部连杆网格）沿整条装配轨迹的最小间距，在 base_link 坐标系里算。
        tcps = {s: (base @ tcp(q, s))[:3, 3] for s in ('left', 'right')}
        inv = np.linalg.inv(base)
        report = {'target_world_m': target.tolist(), 'tcp_world_m': {k: v.tolist() for k, v in tcps.items()},
                  'tcp_gap_m': float(np.linalg.norm(tcps['left'] - tcps['right'])),
                  'working_distance_m': base_cfg['working_distance_m'], 'fixture_world_m': fixture.tolist(), 'fixture_depth_mm': args.insert_depth_m * 1000, 'elevation_deg': base_cfg['elevation_deg'], 'fov_width_m':base_cfg['fov_width_m'], 'trajectory_frames':len(traj), 'trajectory_stride':15, 'body_model': {'radius_m': args.body_radius_m, 'length_m': args.body_length_m},
                  'candidates': {}}
        sample = traj[::15] + [q]
        for tag, (cfg, geo) in cams.items():
            eye = np.array(geo['microscope']['eye']); tgt = np.array(geo['microscope']['target'])
            axis = (eye - tgt) / np.linalg.norm(eye - tgt)
            a = (inv @ np.r_[eye, 1])[:3]; b = (inv @ np.r_[eye + axis * args.body_length_m, 1])[:3]
            sight_a, sight_b = (inv @ np.r_[tgt, 1])[:3], a
            body_min, sight_min, worst = 1e9, 1e9, None
            for k, joints in enumerate(sample):
                fr = frames(joints)
                for link, pts in meshes.items():
                    if link not in fr: continue
                    world_pts = pts @ fr[link][:3, :3].T + fr[link][:3, 3]
                    d = float(segment_distance(world_pts, a, b).min()) - args.body_radius_m
                    if d < body_min: body_min, worst = d, (k, link)
                    if k == len(sample) - 1 and not link.startswith('link_finger'):
                        # 视线（对准点→物镜）离非指尖连杆的最近距离：太近说明会被遮挡。
                        s = float(segment_distance(world_pts, sight_a + (sight_b - sight_a) * .1, sight_b).min())
                        sight_min = min(sight_min, s)
            # 机身轴线到全局相机视线（眼→目标）的距离：太近说明显微镜会挡住全局相机。
            gp = stage.GetPrimAtPath('/World/global_camera'); gm = np.array(UsdGeom.XformCache().GetLocalToWorldTransform(gp)).T
            g_eye = gm[:3, 3]; g_line = np.linspace(g_eye, target, 200)
            global_min = float(segment_distance(g_line, eye, eye + axis * args.body_length_m).min()) - args.body_radius_m
            report['candidates'][tag] = {'global_camera_sightline_clearance_m': global_min,'eye_world_m': eye.tolist(), 'azimuth_deg': cfg['azimuth_deg'],
                                         'body_clearance_min_m': body_min, 'worst': worst,
                                         'sightline_clearance_at_insertion_m': sight_min}
        (out / 'report.json').write_text(json.dumps(report, indent=2, ensure_ascii=False))
        print(json.dumps(report, indent=2, ensure_ascii=False), flush=True)
    except BaseException:
        import traceback
        traceback.print_exc(); app._app.post_quit(1)
        raise
    finally:
        app.close()


if __name__ == '__main__':
    main()
