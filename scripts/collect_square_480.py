"""Check a workstation or collect one scheduled square insertion with overlapping video export."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
from threading import Thread

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'isaacsim_tools'))
from micromani_export_session import export_sessions
from micromani_lerobot_schema import STAGE_PATH
from verify_square_training import verify

COLLECTION = ROOT/'outputs/collection'
SCHEDULE = ROOT/'config/square_collection_schedule.json'
REFERENCE = ROOT/'config/square_contact_replay_reference.json'


def read(path):
    return json.loads(path.read_text())


def accepted(seed, session, index):
    if index.is_file():
        entry = read(index).get(str(seed), {})
        if entry.get('counted') and entry.get('kind') == 'formal_collection':
            return True
    return any(read(path).get('formal') for path in (session/'formal'/str(seed)).glob('attempt_*/completed.json'))


def free_gib(path):
    while not path.exists():
        path = path.parent
    return shutil.disk_usage(path).free / 2**30


def workstation(isaac, session):
    import av
    from importlib.metadata import version
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    if not isaac.is_file() or not os.access(isaac,os.X_OK):
        raise ValueError(f'Isaac Sim python.sh is missing or not executable: {isaac}')
    env = os.environ.copy()
    usd = next((p for p in sorted((isaac.parent/'extscache').glob('omni.usd.libs-*'), reverse=True)
                if (p/'pxr/Usd').is_dir()), None)
    if usd is None:
        raise FileNotFoundError('Isaac Sim bundled USD Python bindings (extscache/omni.usd.libs)')
    env['PYTHONPATH'] = str(usd)
    env['LD_LIBRARY_PATH'] = os.pathsep.join(filter(None,[str(usd/'bin'),env.get('LD_LIBRARY_PATH')]))
    env['PXR_AR_DEFAULT_SEARCH_PATH'] = str(isaac.parent/'kit/mdl/core/Base')
    subprocess.run(['nvidia-smi','--query-gpu=name,memory.total,driver_version','--format=csv'],check=True)
    # Import Kit libraries and resolve USD layers without creating a SimulationApp or stepping physics.
    code = ('from pxr import UsdUtils,Sdf; import scipy,sys; '
            'layers,assets,missing=UsdUtils.ComputeAllDependencies(Sdf.AssetPath(sys.argv[1])); '
            'bad=[str(p) for p in missing if str(p)!="OmniPBR.mdl"]; '
            'sys.exit(f"Missing USD dependencies: {bad}" if bad or not layers else 0)')
    subprocess.run([str(isaac),'-c',code,STAGE_PATH],env=env,check=True)
    if not (isaac.parent/'kit/mdl/core/Base/OmniPBR.mdl').is_file():
        raise FileNotFoundError('Isaac Sim core/Base/OmniPBR.mdl')
    av.Codec('libsvtav1','w')
    print(f'LeRobot {version("lerobot")}, PyAV {av.__version__}, free {free_gib(session):.1f} GiB',flush=True)


def collect(args, row, attempt):
    slot = row['pocket'].split('-')[1]
    trial = attempt/'trial'
    cmd = [sys.executable,str(ROOT/'scripts/run_checked_square_sim.py'),str(attempt/'engine.log'),
           str(args.isaac_python),'-u',str(ROOT/'isaacsim_tools/micromani_record_square_trial.py'),
           '--gpu-480','--physics-hz','480','--split-fingers','--seed',str(row['seed']),
           '--level',str(row['tier']),'--slot',slot,'--schedule',str(SCHEDULE),
           '--grip-replay',str(REFERENCE),'--drive-limit-n',str(read(REFERENCE)['drive_cap_N']),'--out',str(trial)]
    if args.formal:
        cmd.append('--formal')
    env = os.environ.copy()
    env.pop('PYTHONPATH',None)
    started = time.monotonic()
    producer = subprocess.Popen(cmd,cwd=ROOT,env=env)
    physics_elapsed = None
    storage_error = None
    def watch_capture():
        nonlocal physics_elapsed, storage_error
        while producer.poll() is None:
            try:
                producer.wait(timeout=1)
            except subprocess.TimeoutExpired:
                if free_gib(attempt) < args.reserve_gib:
                    storage_error = 'capture stopped at requested free-space reserve'
                    producer.terminate()
        physics_elapsed = time.monotonic()-started

    watcher = Thread(target=watch_capture)
    watcher.start()

    def poll():
        if storage_error:
            raise OSError(storage_error)
        return producer.poll()

    rows = trial/'raw/episode_000000/frames.jsonl'
    try:
        while not (rows.is_file() and rows.stat().st_size):
            if poll() is not None:
                if rows.is_file() and rows.stat().st_size:
                    break
                raise RuntimeError(f'capture ended before first frame; see {attempt}/engine.log')
            time.sleep(.25)
        training = attempt/'training'
        export_sessions([trial/'raw'], training, f'local/square_{row["seed"]}',image_dtype='video',
                        poll_square_producer=poll)
        watcher.join()
        export_elapsed = time.monotonic()-started
        quality = read(trial/'quality.json')
        engine = read(attempt/'engine.physics.json')
        if not engine['physics_log_clean'] or engine['child_exit_code'] != 0 or not quality['passed']:
            raise RuntimeError('capture physics or episode check failed')
        if args.formal and not quality.get('counted_as_accepted_demonstration'):
            raise RuntimeError('episode did not pass formal acceptance')
        proof = verify(training,rows.parent)
        (attempt/'encoded_rgb.json').write_text(json.dumps(proof,indent=2))
        result = dict(seed=row['seed'],pocket=row['pocket'],formal=args.formal,
                      frames=proof['frames'], capture_seconds=physics_elapsed,
                      export_verified_seconds=export_elapsed,total_seconds=time.monotonic()-started)
        marker = attempt/'completed.json'
        tmp = marker.with_suffix('.tmp')
        tmp.write_text(json.dumps(result,indent=2))
        tmp.replace(marker)
        print(json.dumps(result,indent=2))
    finally:
        if producer.poll() is None:
            # The checked simulator wrapper forwards termination to the entire Kit process group.
            producer.terminate()
        producer.wait()
        watcher.join()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    mode=p.add_mutually_exclusive_group(required=True)
    mode.add_argument('--check',action='store_true',help='check installation and print plan without collecting')
    mode.add_argument('--record',action='store_true',help='start one new capture attempt')
    p.add_argument('--isaac-python',type=Path,default=Path(os.environ.get('ISAAC_SIM_ROOT',Path.home()/'isaacsim-5.1.0'))/'python.sh')
    p.add_argument('--session',type=Path,default=COLLECTION/'T3_gpu480')
    p.add_argument('--seed',type=int,required=True)
    p.add_argument('--accepted-index',type=Path,help='transferred formal seed index (default: local collection index)')
    p.add_argument('--formal',action='store_true')
    p.add_argument('--reserve-gib',type=float,default=8.,help='stop before available disk space falls below this reserve')
    args=p.parse_args()
    if not (0 < args.reserve_gib < float('inf')):
        p.error('reserve must be positive and finite')
    if args.accepted_index is not None and not args.accepted_index.is_file():
        p.error(f'accepted seed index not found: {args.accepted_index}')
    if args.accepted_index is None:
        args.accepted_index = COLLECTION/'T3_first_three_verified_training_episodes.json'
    args.isaac_python=args.isaac_python.expanduser().resolve()
    args.session=args.session.expanduser().resolve()
    rows=[r for r in read(SCHEDULE)['rows'] if r['seed']==args.seed and r['task']=='T3']
    if len(rows)!=1:
        p.error('seed must identify one T3 schedule entry')
    row,=rows
    print(f'{row["pocket"]}, seed {args.seed}, session {args.session}',flush=True)
    workstation(args.isaac_python,args.session)
    if args.formal and accepted(args.seed,args.session,args.accepted_index):
        print('Already accepted; skipping.')
        return
    if args.check:
        return
    seed_dir=args.session/('formal' if args.formal else 'commissioning')/str(args.seed)
    seed_dir.mkdir(parents=True,exist_ok=True)
    with (seed_dir/'writer.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        if args.formal and accepted(args.seed,args.session,args.accepted_index):
            return
        if free_gib(seed_dir)<args.reserve_gib+7:
            raise OSError('leave 7 GiB for one trial in addition to the requested reserve')
        attempt = seed_dir/f'attempt_{time.time_ns()}'
        attempt.mkdir()
        print(f'Writing {attempt}',flush=True)
        collect(args,row,attempt)


if __name__=='__main__':
    os.environ.setdefault('HF_HUB_OFFLINE','1')
    def stop(signum,frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,stop)
    main()
