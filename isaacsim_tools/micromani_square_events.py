"""Count demonstrated square-task behaviours from recorded phases and measured stops."""
import json

import numpy as np
from micromani_square_quality import axial_sweep_clearance


def observed_events(frames, quality):
    interruptions={e['attempt']:e for e in quality.get('insertion_attempts', [])
                   if e['kind']=='interrupted_stroke'}
    summary=dict(pickup_retries=0,insertion_retries=0,force_triggered_corrections=0,
                 preventive_corrections=0,pauses=0,lateral_adjustments=0,witnesses=[])
    withdrawal=None
    previous=None
    saw_close=False
    pickup_pending=False
    insertion_pending=None
    for frame in frames:
        info=frame.get('operator_event') or {}
        phase,kind=frame['phase'],info.get('kind')
        signature=(phase,kind,info.get('attempt'))
        if phase=='probe' and kind=='withdraw_and_recenter' and signature!=previous:
            if 'peg_pose_m' in frame and 'block_pose_m' in frame:
                peg,block=np.asarray(frame['peg_pose_m']),np.asarray(frame['block_pose_m'])
                height_mm=float((peg[:3,3]-block[:3,3])@block[:3,2])*1000
                margin=axial_sweep_clearance(peg,block,frame['width_mm'])
                if margin is not None and margin<0.:
                    withdrawal=dict(start_frame=frame['frame_index'],height_mm=height_mm,initial_wall_mm=margin)
        if withdrawal is not None and phase=='align':
            peg,block=np.asarray(frame['peg_pose_m']),np.asarray(frame['block_pose_m'])
            height_mm=float((peg[:3,3]-block[:3,3])@block[:3,2])*1000
            margin=axial_sweep_clearance(peg,block,frame['width_mm'])
            if margin is not None and margin>0. and height_mm>withdrawal['height_mm']:
                summary['preventive_corrections']+=1
                summary['witnesses'].append(dict(kind='preventive_realignment',frame=frame['frame_index'],
                    time_s=frame['sim_time_s'],start_frame=withdrawal['start_frame'],
                    measured_axial_rise_mm=height_mm-withdrawal['height_mm'],
                    initial_wall_mm=withdrawal['initial_wall_mm'],aligned_wall_mm=margin))
                withdrawal=None
        elif phase not in ('probe','align'):
            withdrawal=None
        if signature==previous:
            continue
        previous=signature
        witness=dict(frame=frame['frame_index'],time_s=frame['sim_time_s'])
        if phase=='pick_retry' and saw_close:
            pickup_pending=True
        if phase=='close':
            if pickup_pending:
                summary['pickup_retries']+=1
                summary['witnesses'].append(dict(kind='repeated_close',**witness))
            saw_close=True
            pickup_pending=False
        if phase=='withdraw' and kind=='insertion_retry':
            evidence=interruptions.get(info['attempt']-1)
            if evidence and evidence['reason']==info['reason']:
                insertion_pending=evidence
        if phase=='insert' and insertion_pending is not None:
            summary['insertion_retries']+=1
            summary['force_triggered_corrections']+=int(insertion_pending['reason']=='force_limit')
            summary['witnesses'].append(dict(kind='insertion_reentry',prior_stop=insertion_pending,**witness))
            insertion_pending=None
        if kind=='pause':
            summary['pauses']+=1
        if kind=='lateral_adjustment':
            summary['lateral_adjustments']+=1
    return summary


def recorded_events(directory, quality):
    with (directory/'expert.jsonl').open() as source:
        return observed_events((json.loads(line) for line in source),quality)
