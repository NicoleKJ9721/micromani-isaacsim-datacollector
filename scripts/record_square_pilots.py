"""Record the scheduled T3 square insertion pilots on Isaac Sim, resuming at episode boundaries."""
import argparse
import fcntl
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]


def select_rows(rows,seed,count,level,formal=False):
    choices=sorted((r for r in rows if r['task']=='T3' and r['seed']>=seed
                    and (level is None or r['tier']==level)),key=lambda r:r['seed'])
    selected=choices[:count]
    if count<1 or len(selected)!=count or len({r['seed'] for r in selected})!=count:
        raise ValueError('not enough unique T3 schedule entries for the requested seed, level and count')
    if formal:
        # Shuffle within each batch while preserving the order of remaining seeds on resume.
        selected.sort(key=lambda row:(row['batch'],hashlib.sha256(f"square-order-{row['seed']}".encode()).digest()))
    return selected


def passed(folder,row,formal=False):
    physics=folder/'engine.physics.json'
    quality=folder/'trial/quality.json'
    session=folder/'trial/raw/session.json'
    if not all(p.is_file() for p in (physics,quality,session)):
        return False
    engine=json.loads(physics.read_text())
    if not engine['physics_log_clean'] or engine['child_exit_code']!=0:
        return False
    init=folder/'trial/physics_initialization.json'
    if init.is_file() and json.loads(init.read_text())['valid'] is not True:
        return False
    result=json.loads(quality.read_text())
    episode,=json.loads(session.read_text())['episodes']
    if episode['randomization']['schedule']!=row:
        raise ValueError(f'pilot seed has changed schedule: {folder}')
    if formal and (not result.get('counted_as_accepted_demonstration') or episode['outcome']!='success'):
        return False
    return (result['passed'] and episode['quality']==result and episode['status']=='saved'
            and episode['outcome'] in ('unlabeled','success') and episode['frames']>0)


def collect(root,rows,resume,launch,formal=False):
    root.mkdir(parents=True,exist_ok=resume)
    with (root/'writer.lock').open('a') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        for row in rows:
            slot=root/str(row['seed'])
            slot.mkdir(exist_ok=True)
            attempts=sorted(slot.glob('attempt_*'))
            label='formal trial' if formal else 'pilot'
            if any(passed(folder,row,formal) for folder in attempts):
                print(f"Reusing saved {row['pocket']} {label}, seed {row['seed']}",flush=True)
                continue
            folder=slot/f'attempt_{len(attempts):04d}'
            folder.mkdir()
            print(f"Recording {row['pocket']} {label} at {folder}",flush=True)
            if launch(row,folder,lock.fileno())!=0 or not passed(folder,row,formal):
                print(f"{label.capitalize()} stopped at {folder}",flush=True)
                return False
    return True


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',type=Path,required=True)
    parser.add_argument('--schedule',type=Path,required=True)
    parser.add_argument('--grip-replay',type=Path,required=True)
    parser.add_argument('--isaac-python',type=Path,default=Path.home()/'isaacsim-5.1.0/python.sh')
    parser.add_argument('--seed',type=int,required=True)
    parser.add_argument('--count',type=int,required=True,help='number of scheduled pilot episodes')
    parser.add_argument('--level',type=int,choices=(1,2,3))
    parser.add_argument('--resume',action='store_true',help='reuse verified pilots and retry incomplete seeds in a fresh directory')
    parser.add_argument('--formal',action='store_true',help='record scheduled demonstrations after pilot verification')
    args=parser.parse_args()
    schedule=args.schedule.resolve()
    replay=args.grip_replay.resolve()
    fit=json.loads(replay.read_text())
    rows=select_rows(json.loads(schedule.read_text())['rows'],args.seed,args.count,args.level,formal=args.formal)
    def launch(row,folder,lockfd):
        # The supervisor holds the writer lock if the driver is interrupted while Isaac is still running.
        command=[sys.executable,str(ROOT/'scripts/run_checked_square_sim.py'),str(folder/'engine.log'),
                 str(args.isaac_python),'-u',str(ROOT/'isaacsim_tools/micromani_record_square_trial.py'),
                 '--split-fingers','--level',str(row['tier']),'--slot',row['pocket'].split('-')[1],
                 '--seed',str(row['seed']),'--schedule',str(schedule),'--grip-replay',str(replay),
                 '--drive-limit-n',str(fit['drive_cap_N']),'--out',str(folder/'trial')]
        if args.formal:
            command.append('--formal')
        return subprocess.call(command,pass_fds=(lockfd,),cwd=ROOT)
    return collect(args.session.resolve(),rows,args.resume,launch,formal=args.formal)


if __name__=='__main__':
    raise SystemExit(0 if main() else 1)
