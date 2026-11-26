"""Count demonstrated square-task behaviours from recorded phases and measured stops."""
import json
from itertools import groupby

import numpy as np
from micromani_square_quality import axial_sweep_clearance


def observed_events(frames, quality):
    interruptions={e['attempt']:e for e in quality.get('insertion_attempts', [])
                   if e['kind']=='interrupted_stroke'}
    probe_stops=[e for e in quality.get('insertion_attempts',[]) if e['kind']=='probe_contact']
    summary=dict(pickup_retries=0,insertion_retries=0,force_triggered_corrections=0,
                 preventive_corrections=0,pauses=0,lateral_adjustments=0,witnesses=[])
    withdrawal=None
    previous=None
    last_close=retry_from=widest_mm=close_start=None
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
                    stop=next((e for e in probe_stops if 0 <= frame['sim_time_s']-e['sim_time_s'] <= 1/30+1e-6),None)
                    withdrawal=dict(start_frame=frame['frame_index'],height_mm=height_mm,initial_wall_mm=margin,stop=stop)
        if withdrawal is not None and phase=='align':
            peg,block=np.asarray(frame['peg_pose_m']),np.asarray(frame['block_pose_m'])
            height_mm=float((peg[:3,3]-block[:3,3])@block[:3,2])*1000
            margin=axial_sweep_clearance(peg,block,frame['width_mm'])
            if margin is not None and margin>0. and height_mm>withdrawal['height_mm']:
                stop=withdrawal.get('stop')
                if stop is None:
                    summary['preventive_corrections']+=1
                else:
                    insertion_pending=stop
                summary['witnesses'].append(dict(kind='measured_contact_realignment' if stop else 'preventive_realignment',
                    frame=frame['frame_index'],time_s=frame['sim_time_s'],start_frame=withdrawal['start_frame'],
                    measured_axial_rise_mm=height_mm-withdrawal['height_mm'],
                    initial_wall_mm=withdrawal['initial_wall_mm'],aligned_wall_mm=margin))
                withdrawal=None
        elif phase not in ('probe','align'):
            withdrawal=None
        if 'reported_jaw_gap_mm' in frame:
            gap=(frame['reported_jaw_gap_mm'],frame['measured_jaw_gap_mm'])
            if phase=='pick_retry' and (previous is None or previous[0]!='pick_retry'):
                retry_from=last_close
                widest_mm=retry_from[1] if retry_from is not None else None
            if retry_from is not None and phase!='close' and gap[0]>retry_from[0]:
                widest_mm=max(widest_mm,gap[1])
            if phase=='close':
                if previous is None or previous[0]!='close':
                    close_start=gap
                if (retry_from is not None and widest_mm>retry_from[1]
                        and gap[0]<close_start[0] and gap[1]<close_start[1]):
                    summary['pickup_retries']+=1
                    summary['witnesses'].append(dict(kind='repeated_close',frame=frame['frame_index'],
                        time_s=frame['sim_time_s'],first_close_mm=retry_from[1],reopened_mm=widest_mm,
                        second_close_start_mm=close_start[1],second_close_mm=gap[1]))
                    retry_from=None
                last_close=gap
        if signature==previous:
            continue
        previous=signature
        witness=dict(frame=frame['frame_index'],time_s=frame['sim_time_s'])
        if phase=='withdraw' and kind=='insertion_retry':
            evidence=interruptions.get(info['attempt']-1)
            if evidence and evidence['reason']==info['reason']:
                insertion_pending=evidence
        if phase=='insert' and insertion_pending is not None:
            summary['insertion_retries']+=1
            summary['force_triggered_corrections']+=int(insertion_pending['reason'] in ('force_limit','contact_rise'))
            summary['witnesses'].append(dict(kind='insertion_reentry',prior_stop=insertion_pending,**witness))
            insertion_pending=None
        if kind=='pause':
            summary['pauses']+=1
        if kind=='lateral_adjustment':
            summary['lateral_adjustments']+=1
    return summary


def operator_motion_witnesses(tags, positions_m, latency_frames):
    """Measure each tagged pause or world-Y adjustment in the recorded TCP samples."""
    positions=np.asarray(positions_m,dtype=float)
    witnesses=[]
    for (phase,kind,dy),indices in groupby(range(len(tags)),key=tags.__getitem__):
        if kind not in ('pause','lateral_adjustment'):
            continue
        group=list(indices)
        start,end=group[0],group[-1]
        # The recorder samples the current state before issuing the next physics command.
        first=start+latency_frames+1
        last=end if kind=='pause' else end+latency_frames+1
        complete=(first<last<len(tags) and (kind=='pause' or dy is not None)
                  and bool(np.isfinite(positions[first:last+1]).all()))
        row=dict(phase=phase,kind=kind,first_frame=start,last_frame=end,complete_window=complete)
        witnesses.append(row)
        if not complete:
            continue
        row.update(first_measured_frame=first,last_measured_frame=last)
        displacement=(positions[first:last+1]-positions[first])*1e6
        if kind=='pause':
            row['peak_tcp_excursion_um']=float(np.linalg.norm(displacement,axis=1).max())
        else:
            y=displacement[:,1]
            peak=int(np.argmax(np.sign(dy)*y))
            row.update(requested_dy_um=dy,outbound_dy_um=float(y[peak]),
                       return_dy_um=float(y[-1]-y[peak]),residual_dy_um=float(y[-1]),
                       peak_frame=first+peak)
    return witnesses



def recorded_events(directory, quality):
    tags=[]
    positions=[]
    def paired_frames():
        with (directory/'expert.jsonl').open() as expert, (directory/'frames.jsonl').open() as public:
            for a,b in zip(expert,public,strict=True):
                truth,sensors=json.loads(a),json.loads(b)
                if truth['frame_index']!=sensors['frame_index'] or abs(truth['sim_time_s']-sensors['simulation_time'])>1e-6:
                    raise ValueError('unpaired square behaviour record')
                truth['reported_jaw_gap_mm']=2000*sensors['observation_state'][6]
                truth['measured_jaw_gap_mm']=2000*sensors['measured_state'][6]
                event=truth.get('operator_event') or {}
                tags.append((truth['phase'],event.get('kind'),event.get('dy_um')))
                pose=truth.get('tcp_pose_m')
                positions.append(np.asarray(pose)[:3,3] if pose is not None else [np.nan]*3)
                yield truth
    summary=observed_events(paired_frames(),quality)
    session=json.loads((directory.parent/'session.json').read_text())
    episode=next(e for e in session['episodes'] if e['directory']==directory.name)
    latency=episode.get('errorInjection',{}).get('action_latency_frames',0)
    summary['operator_motion']=operator_motion_witnesses(tags,positions,latency)
    return summary
