"""Run one square-task simulation and stop if PhysX reports an unusable collision mesh."""
import json
import os
from pathlib import Path
import signal
import subprocess
import sys


def cooking_failure(line):
    line=line.lower()
    return ('omni.physx' in line and any(text in line for text in
            ('cooking fail','failed to cook','failed to allocate memory','physx abort error')))


def stop_job(process):
    if process.poll() is None:
        os.killpg(process.pid,signal.SIGTERM)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid,signal.SIGKILL)
            process.wait()


def run(log,command):
    first_error=None
    with log.open('x') as out:
        proc=subprocess.Popen(command,stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                              text=True,errors='replace',start_new_session=True)
        try:
            with proc.stdout as stream:
                for line in stream:
                    out.write(line)
                    out.flush()
                    if cooking_failure(line):
                        first_error=line.strip()
                        stop_job(proc)
                        break
            code=proc.wait()
        finally:
            stop_job(proc)
    proof=dict(physics_log_clean=first_error is None,first_physics_error=first_error,
               child_exit_code=code,log=str(log.resolve()))
    log.with_suffix('.physics.json').write_text(json.dumps(proof,indent=2))
    return 2 if first_error else code


if __name__=='__main__':
    if len(sys.argv)<3:
        raise SystemExit('usage: run_checked_square_sim.py RUN.log ISAAC_PYTHON SCRIPT [ARGS...]')
    def interrupted(signum,frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM,interrupted)
    raise SystemExit(run(Path(sys.argv[1]),sys.argv[2:]))
