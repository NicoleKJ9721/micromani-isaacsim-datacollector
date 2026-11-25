#!/usr/bin/env python3
"""本地 Isaac Sim 遥操作录制。终端控制 episode，UDP 接入 PICO/外部目标。"""
from __future__ import annotations
import argparse
import hashlib
import io
import json
import queue
import socket
import sys
import threading
import time
import traceback
from pathlib import Path
from micromani_lerobot_schema import STAGE_PATH
from micromani_sim_contract import SimContract, validate_action
from micromani_episode import EpisodeSession


def parse_args():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--stage', default=STAGE_PATH)
    p.add_argument('--calibration',required=True)
    p.add_argument('--session',required=True)
    p.add_argument('--task',required=True)
    p.add_argument('--fps',type=int,default=30)
    p.add_argument('--initial-state-json',help='Public robot encoder snapshot for a new episode initialization only')
    p.add_argument('--profile-advance',action='store_true',help='Report measured controller, physics and rendering wall times')
    p.add_argument('--physics-hz',type=int,default=960)
    p.add_argument('--free-motion-physics-hz',type=int,default=0,help='Optional lower rate only when fingers are over 15 mm above table and contact-free')
    p.add_argument('--host',default='127.0.0.1')
    p.add_argument('--port',type=int,default=49010)
    p.add_argument('--resume',action='store_true')
    p.add_argument('--headless',action='store_true')
    p.add_argument('--view-camera',default='/World/global_camera',help='GUI preview camera; does not change recorded cameras')
    p.add_argument('--api-port',type=int,default=0,help='loopback sensor/control HTTP API; 0 disables')
    p.add_argument('--camera-preview-port',type=int,default=0,help='loopback live camera preview; 0 disables')
    p.add_argument('--keep-open',action='store_true',help='烟测保存后保留可交互仿真窗口')
    p.add_argument('--smoke-frames',type=int,default=0,help='固定 home 目标的仿真烟测，非真人示教')
    p.add_argument('--microscope-config',default=None,help='显微成像单元配置，默认 config/microscope_camera.json')
    p.add_argument('--error-config',default=None,help='执行链误差注入配置，默认 config/sim_error_injection.json')
    p.add_argument('--randomize-tray', action='store_true', help='Randomize stock in WLT pockets at initialization and explicit reset tray only')
    p.add_argument('--error-seed',type=int,default=0,help='误差抽样种子基数；第 k 段使用 seed+k')
    return p.parse_args()


def camera_sample(camera, shape=(480,640,3)):
    """shape=None 时不检查尺寸（仅预览用）。"""
    from micromani_collect_isaac import as_uint8_rgb
    import math
    frame=camera.get_current_frame()
    stamp=float(frame['rendering_time'])
    if not math.isfinite(stamp): raise ValueError('invalid camera timestamp')
    rgb=as_uint8_rgb(frame['rgb'])
    if shape is not None and rgb.shape!=tuple(shape): raise ValueError(f'bad camera image shape {rgb.shape}, expected {tuple(shape)}')
    return rgb,stamp


def synchronize_cameras(world, cameras, max_renders=12, shapes=None):
    """Wait for this physics step's images without advancing physics or retiming frames."""
    target=float(world.current_time)
    shapes=shapes or {}
    for attempt in range(max_renders+1):
        samples = {name: camera_sample(camera, shapes.get(name,(480,640,3))) for name, camera in cameras.items()}
        stamps = {name: stamp for name, (_, stamp) in samples.items()}
        if all(abs(stamp-target)<1e-6 for stamp in stamps.values()):
            return samples
        if attempt<max_renders:
            world.render()
    raise ValueError(f'camera synchronization timeout: physics={target}, cameras={stamps}')


def main():
    args=parse_args()
    calibration = json.loads(Path(args.calibration).read_text())
    from micromani_microscope import load_config as load_microscope
    from micromani_error_injection import load_config as load_errors, ErrorInjector, DelayLine
    if args.resume:
        saved = json.loads((Path(args.session) / 'session.json').read_text())
        contract = SimContract.from_metadata(saved['dataContract'])
        if contract.config != calibration: raise ValueError('calibration differs from the resumed session; create a new dataset')
    else:
        contract = SimContract(calibration, microscope=load_microscope(args.microscope_config), wrist_lowpass=True)
    error_cfg = load_errors(args.error_config)
    # v4 起 state 记指令值；旧版本续录保持原来的实测语义，避免同一数据集混用两种含义。
    commanded_state = contract.microscope is not None
    if args.fps<=0 or args.physics_hz<args.fps or args.physics_hz%args.fps or args.smoke_frames<0: raise ValueError('invalid frame rate/count')
    if args.free_motion_physics_hz and (args.free_motion_physics_hz<args.fps or args.free_motion_physics_hz%args.fps or args.free_motion_physics_hz>args.physics_hz): raise ValueError('invalid free-motion physics rate')
    stage=Path(args.stage).resolve()
    stage_identity={'path':str(stage),'sha256':hashlib.sha256(stage.read_bytes()).hexdigest()}
    from isaacsim import SimulationApp
    app=SimulationApp({'headless':args.headless,'renderer':'RaytracedLighting','fast_shutdown':True})
    session=None; sock=None; preview=None; api=None
    try:
        import numpy as np
        import omni.usd
        import carb
        for setting in ("/exts/isaacsim.core.throttling/enable_async", "/app/asyncRendering", "/app/asyncRenderingLowLatency", "/omni/replicator/asyncRendering"):
            carb.settings.get_settings().set(setting, False)
        from PIL import Image
        from isaacsim.core.api import World
        from isaacsim.core.prims import Articulation
        from isaacsim.sensors.camera import Camera
        from micromani_lerobot_schema import ARTICULATION_ROOT,CAMERA_SPECS,DEFAULT_HOME_ACTION
        from micromani_collect_isaac import get_dof_names,get_control_state,read_force_torque,apply_control_action
        if omni.usd.get_context().open_stage(str(stage)) is False: raise RuntimeError('cannot open stage')
        for _ in range(60): app.update()
        if contract.microscope is not None:
            # 只在运行时 stage 中加入显微相机，不改写 USD 文件，舞台哈希保持不变。
            from micromani_microscope import apply_to_stage
            apply_to_stage(omni.usd.get_context().get_stage(), contract.microscope)
            for _ in range(5): app.update()
        if not args.headless:
            from omni.kit.viewport.utility import get_active_viewport
            viewport=get_active_viewport()
            if viewport: viewport.set_active_camera(args.view_camera)
        # 每个数据帧一个明确物理步和渲染步，磁盘写入只影响墙钟速度。
        tray = None
        placement = None
        if args.randomize_tray:
            if not commanded_state or not error_cfg['enabled']:
                raise ValueError('tray randomization requires v4 and enabled simulation errors')
            from micromani_tray_reset import TrayReset
            tray = TrayReset(omni.usd.get_context().get_stage(), stage.with_name('placement.json'), error_cfg['grasp_pose_offset'])
        world=World(stage_units_in_meters=1.,physics_dt=1/args.physics_hz,rendering_dt=1/args.fps)
        from micromani_grip_sensing import create_finger_sensors,read_grip_sensors
        grip_sensors=create_finger_sensors(dt=1/args.fps)
        world.reset()
        if tray is not None:
            tray.bind()
            placement = tray.apply(args.error_seed)
        for sensor in grip_sensors.values(): sensor.initialize()
        robot=Articulation(ARTICULATION_ROOT); robot.initialize()
        names=get_dof_names(robot); indices={n:i for i,n in enumerate(names)}
        cameras={}
        camera_paths={name:spec['prim_path'] for name,spec in CAMERA_SPECS.items()}
        if contract.microscope is not None:
            camera_paths.update({name:contract.microscope['prim_paths'][key] for name,key in (('microscope','micro'),('microscope_roi','micro_roi'))})
        if set(camera_paths)!=set(contract.camera_keys): raise RuntimeError('camera set does not match the data contract')
        for name,path in camera_paths.items():
            h,w,_=contract.camera_shapes[name]
            camera=Camera(prim_path=path,resolution=(w,h),frequency=args.fps)
            camera.initialize(); camera.add_rgb_to_frame(); cameras[name]=camera
        action=validate_action(DEFAULT_HOME_ACTION)
        if args.initial_state_json:
            from micromani_lerobot_schema import CONTROL_ORDER
            initial=json.loads(Path(args.initial_state_json).read_text())['state']
            action=validate_action([initial[k] for k in CONTROL_ORDER])
        from micromani_motion import JointMotion,drive_targets
        # One initialization reset; every subsequent movement uses physical drives.
        from micromani_clearance import PlatformClearance
        clearance = PlatformClearance.from_stage(omni.usd.get_context().get_stage())
        clearance.check(action, action)
        apply_control_action(robot,indices,action)
        motion=JointMotion(action, clearance)
        # 误差注入：指令 → (延迟) → 运动规划参考 → (直线轴偏差/空程、转轴重复定位) → 物理驱动。
        errors={'injector':ErrorInjector(error_cfg,args.error_seed),'frame':0}
        errors['injector'].on_target(action)
        delay=DelayLine(errors['injector'].latency_frames)
        def submit(target):
            if delay.frames==0:
                motion.submit(target); errors['injector'].on_target(target)
            else:
                validate_action(target); delay.push(errors['frame'],list(target))
        def release_delayed():
            for target in delay.due(errors['frame']):
                try: motion.submit(target); errors['injector'].on_target(target)
                except (ValueError,RuntimeError) as exc: print('Delayed command rejected:',exc,flush=True)
        current_physics_hz=args.physics_hz
        if args.free_motion_physics_hz:
            from micromani_robot_calibration import frames as robot_frames, meshes as robot_meshes
            from micromani_step_rate import select_physics_hz
        advance_cost={'controller_s':0.,'physics_s':0.,'render_s':0.,'frames':0}
        from micromani_wrist_filter import WristLowpass
        wrist_filter = WristLowpass(contract.metadata()['forceModel']['lowpass']['cutoffHz']) if contract.wrist_lowpass else None
        wrist_readings = None

        def current_wrist():
            if wrist_filter is None:
                return read_force_torque(robot, indices, 'HKVL-36A')
            return wrist_readings, wrist_filter.values

        def advance():
            nonlocal current_physics_hz, wrist_readings
            release_delayed()
            if args.free_motion_physics_hz and advance_cost['frames']>=30:
                measured=get_control_state(robot,names);rf=robot_frames(measured)
                low=min(float((pts@rf[name][:3,:3].T+rf[name][:3,3])[:,2].min()) for name,pts in robot_meshes.items() if name.startswith('link_finger'))
                contacts=[v for g in read_grip_sensors(grip_sensors).values() for v in g['finger_contact_n']]
                closing=any(abs(motion.target[i]-measured[i])>1e-5 for i in (6,13))
                rate=select_physics_hz(low,contacts,closing,args.physics_hz,args.free_motion_physics_hz)
                if rate!=current_physics_hz:
                    world.set_simulation_dt(physics_dt=1/rate,rendering_dt=1/args.fps)
                    current_physics_hz=rate
                    print('PHYSICS_RATE '+str(rate),flush=True)
                    if api:api.schema['current_physics_hz']=rate
            for _ in range(current_physics_hz//args.fps):
                tick=time.perf_counter()
                reference=motion.step(1/current_physics_hz,errors['injector'].command_frame(get_control_state(robot,names)))
                drive_targets(robot,indices,errors['injector'].physical(reference))
                advance_cost['controller_s']+=time.perf_counter()-tick
                tick=time.perf_counter();world.step(render=False)
                if wrist_filter is not None:
                    wrist_readings, quantized = read_force_torque(robot, indices, 'HKVL-36A')
                    filtered = wrist_filter.update(quantized, 1 / current_physics_hz)
                    for side, values in zip(('left_wrist', 'right_wrist'), (filtered[:6], filtered[6:])):
                        wrist_readings[side]['wrench'] = values
                advance_cost['physics_s']+=time.perf_counter()-tick
            tick=time.perf_counter();world.render()
            advance_cost['render_s']+=time.perf_counter()-tick
            advance_cost['frames']+=1
            errors['frame']+=1
            if args.profile_advance and advance_cost['frames']%30==0:
                print('ADVANCE_PROFILE '+json.dumps(advance_cost),flush=True)
        def settle_tray():
            for _ in range(args.fps): advance()

        def verify_stock():
            tray.verify(placement, settle_tray)
            if placement['failed_pockets']:
                print('TRAY_RESET_REJECTED ' + json.dumps(placement['failed_pockets']), flush=True)

        for _ in range(60): advance()
        if tray is not None: verify_stock()
        if not robot.is_physics_handle_valid(): raise RuntimeError('invalid articulation physics handle')
        # 先预检相机，不通过补帧或重试步进来伪造同帧同步。
        def capture():
            samples = synchronize_cameras(world, cameras, shapes=contract.camera_shapes)
            images={}; timestamps={}
            for name, (rgb, stamp) in samples.items():
                buf=io.BytesIO(); Image.fromarray(rgb).save(buf,format='PNG')
                images[name]=buf.getvalue(); timestamps[name]=stamp
            return images,timestamps
        synchronize_cameras(world, cameras, shapes=contract.camera_shapes)
        if args.camera_preview_port or args.api_port:
            from micromani_camera_preview import CameraPreview
            preview=CameraPreview(args.camera_preview_port)
            preview.publish(cameras,world.current_time)
            print(f'Live camera preview: http://127.0.0.1:{preview.server.server_port}/frame',flush=True)
        # 使用原始仿真时间；不通过偏移修饰过时的相机帧。
        session=EpisodeSession(args.session,contract,fps=args.fps,task=args.task,
                               stage=stage_identity,resume=args.resume)
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.bind((args.host,args.port)); sock.setblocking(False)
        if args.api_port:
            from micromani_api import SimulationAPI
            api=SimulationAPI(args.api_port, fps=args.fps, preview=preview)
            api.schema['actuator_configuration']=omni.usd.get_context().get_stage().GetRootLayer().customLayerData.get('assemblyPhysics',{})
            api.schema.update(control_mode="bounded_quintic_joint_trajectory_physical_drive",physics_hz=args.physics_hz,command_semantics="applied means trajectory accepted; consult state.motion for physical completion",command_order="one HTTP command per sensor frame; busy motions reject new commands")
            api.schema['wrist_force_model'] = contract.metadata()['forceModel']
            api.schema['stop_semantics'] = 'hold_measured_arm_positions_preserve_applied_gripper_references_v1'
            print(f'Sensor/control API: http://127.0.0.1:{args.api_port}/v1/schema',flush=True)
        active_command_id=None
        def publish_sensors():
            if api:
                ft,_=current_wrist()
                state = get_control_state(robot,names)
                api.publish(sim_time=world.current_time,state=state,
                            action=action,force_torque=ft,grip=read_grip_sensors(grip_sensors),motion={**motion.snapshot(state),"command_id":active_command_id})
        def poll_control(action,action_time,source):
            nonlocal active_command_id
            sim_time=float(world.current_time)
            if api and api.consume_stop():
                motion.stop(errors['injector'].command_frame(get_control_state(robot,names)),preserve_grippers=True)
                delay.clear(); errors['injector'].on_target(motion.target)
                # Drop stale datagrams too; stop takes precedence over both transports.
                for _ in range(256):
                    try: sock.recvfrom(65535)
                    except BlockingIOError: break
                return list(motion.target),sim_time,'stop_hold'
            for _ in range(256):
                try: raw,addr=sock.recvfrom(65535)
                except BlockingIOError: break
                try:
                    packet=json.loads(raw)
                    candidate=validate_action(packet['axes'])
                    submit(candidate)
                    active_command_id=None
                    action=candidate; action_time=sim_time
                    source=f"udp:{addr[0]}:{str(packet.get('source','external_control'))[:80]}"
                except (ValueError,KeyError,TypeError,RuntimeError) as exc: print('Packet rejected:',exc,flush=True)
            if api:
                action,command_id=api.apply_next(action,submit,sim_time)
                if command_id: active_command_id=command_id; action_time=sim_time; source='http:'+command_id
            return action,action_time,source
        publish_sensors()
        commands=queue.Queue()
        def stdin_commands():
            for line in sys.stdin: commands.put(line.strip())
            commands.put('eof')
        def start_episode():
            # 每段重新抽一次误差参数（seed+段号），并把实际参数写进 session.json。
            if placement is not None and placement['failed_pockets']:
                raise RuntimeError('tray did not settle in its pockets; use reset tray before recording')
            seed=args.error_seed+len(session.data['episodes'])
            injector = ErrorInjector(error_cfg,seed)
            injector.on_target(motion.target)
            params = injector.sampled()
            if placement is not None:
                params['grasp_pose_offset_applied'] = True
                params['last_tray_reset'] = placement
            session.start(extra={'errorInjection':params} if commanded_state else None)
            errors['injector'] = injector
        if not args.smoke_frames:
            threading.Thread(target=stdin_commands,daemon=True).start()
        else: start_episode()
        action_time=float(world.current_time)
        source='synthetic_smoke' if args.smoke_frames else 'initial_home_hold'
        print('Commands: start | save success/failure/unlabeled | discard | reset | reset tray | finish',flush=True)
        running=True
        while app.is_running() and running:
            tick=time.monotonic()
            while not commands.empty():
                command=commands.get_nowait().split()
                if not command: continue
                try:
                    if command[0]=='start': start_episode()
                    elif command[0]=='save': session.save(command[1] if len(command)>1 else 'unlabeled')
                    elif command[0]=='discard': session.discard()
                    elif command == ['reset','tray']:
                        if tray is None: raise ValueError('start with --randomize-tray to reset the tray')
                        if session.active or delay.queue or motion.status in ('moving', 'settling'):
                            raise RuntimeError('save/discard and return both arms home before resetting the tray')
                        measured = errors['injector'].command_frame(get_control_state(robot,names))
                        if any(abs(a-b)>tol for a,b,tol in zip(measured,DEFAULT_HOME_ACTION,motion.tolerance)):
                            raise RuntimeError('both arms must be at home before resetting the tray')
                        placement = tray.apply(placement['seed'] + 1)
                        settle_tray()
                        verify_stock()
                    elif command==['reset']:
                        if session.active: raise RuntimeError('save/discard before reset')
                        delay.clear(); motion.submit(list(DEFAULT_HOME_ACTION)); errors['injector'].on_target(motion.target)
                        action=list(DEFAULT_HOME_ACTION); action_time=float(world.current_time); source='manual_reset'
                    elif command[0]=='finish': session.finish(); running=False
                    elif command[0]=='eof':
                        session.interrupt('terminal closed'); running=False
                    else: raise ValueError('unknown command')
                    print('episode:',session.active,'closed:',session.closed,flush=True)
                except (ValueError,RuntimeError) as exc: print('Command rejected:',exc,flush=True)
            if not running: break
            sim_time=float(world.current_time)
            if not world.is_playing():
                app.update(); time.sleep(.01); continue
            if session.active and session.active['status']=='recording':
                images,timestamps=capture()
                _,force=current_wrist()
                grip = read_grip_sensors(grip_sensors)
                measured=get_control_state(robot,names)
                if commanded_state:
                    # 与实机一致：轴为指令值（控制卡计数），夹爪为实测开口并按读数精度量化。
                    state_before_action=list(motion.reference)
                    for i in (6,13): state_before_action[i]=measured[i]
                    state_before_action=errors['injector'].quantize_gripper(state_before_action)
                else: state_before_action=measured
                action,action_time,source=poll_control(action,action_time,source)
                session.append(sim_time=sim_time,state=state_before_action,action=action,force=force,measured_state=measured,
                    images=images,source_times={'state':sim_time,'force':sim_time,
                        **timestamps},
                    action_time=action_time,action_source=source,
                    finger_contact_n=[value for side in ('left', 'right') for value in grip[side]['finger_contact_n']])
            else:
                action,action_time,source=poll_control(action,action_time,source)
            advance()
            if preview: preview.publish(cameras,world.current_time)
            publish_sensors()
            if args.smoke_frames and session.frame_count>=args.smoke_frames:
                session.save('unlabeled'); session.finish()
                print(f'Saved {session.frame_count} synchronized frames to {args.session}',flush=True)
                if args.keep_open and not args.headless:
                    print('Verification complete. Close the Isaac Sim window to exit.',flush=True)
                    while app.is_running():
                        preview_tick=time.monotonic()
                        if not world.is_playing():
                            app.update(); time.sleep(.01); continue
                        action,action_time,source=poll_control(action,action_time,source)
                        advance()
                        publish_sensors()
                        if preview: preview.publish(cameras,world.current_time)
                        time.sleep(max(0,1/args.fps-(time.monotonic()-preview_tick)))
                break
            if not args.smoke_frames: time.sleep(max(0,1/args.fps-(time.monotonic()-tick)))
        if args.smoke_frames and not session.closed:
            raise RuntimeError(f'smoke recording incomplete: {session.frame_count}/{args.smoke_frames} frames')
    except BaseException as exc:
        traceback.print_exc()
        if session: session.interrupt(exc)
        app._app.post_quit(1)
        raise
    finally:
        if session and session.active and session.active['status']=='recording': session.interrupt('application closed')
        if api: api.close()
        if preview: preview.close()
        if sock: sock.close()
        app.close()


if __name__=='__main__': main()
