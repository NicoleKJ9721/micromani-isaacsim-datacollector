"""将已保存的仿真 episodes 事务式导出为 LeRobot；保留原始数据。"""
from __future__ import annotations
import json
import math
import shutil
import time
import uuid
from pathlib import Path
import numpy as np
from PIL import Image
from micromani_sim_contract import SimContract, finite_vector, validate_action


def read_episode(root, episode, metadata, contract):
    contract.validate_metadata(episode['dataContract'])
    folder=root/episode['directory']
    if not folder.resolve().is_relative_to(root.resolve()): raise ValueError('episode path escapes session')
    rows=[json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines() if line.strip()]
    if not rows or len(rows)!=episode['frames']: raise ValueError('episode frame count mismatch')
    last=None
    for i,row in enumerate(rows):
        if row['frame_index']!=i or not math.isfinite(row['timestamp']) or abs(row['timestamp']-i/metadata['fps'])>1e-6:
            raise ValueError('invalid frame index/timestamp')
        t=row['simulation_time']
        if not math.isfinite(t) or (last is not None and abs(t-last-1/metadata['fps'])>1e-6):
            raise ValueError('simulation clock gap')
        last=t
        times=row['source_times']
        if set(times)!={'state','force',*contract.camera_keys} or any(not math.isfinite(v) or abs(v-t)>1e-6 for v in times.values()):
            raise ValueError('unaligned sources')
        if not math.isfinite(row['action_time']) or row['action_time']>t+1e-8 or not row['action_source']:
            raise ValueError('invalid action provenance')
        finite_vector(row['observation_state'],14); validate_action(row['action'])
        finite_vector(row['observation_force_torque'],12)
        contract.to_dataset(row['observation_state']); contract.to_dataset(row['action'])
        for camera in contract.camera_keys:
            path=folder/row['images'][camera]
            if not path.resolve().is_relative_to(folder.resolve()): raise ValueError('image path escapes episode')
    return folder,rows


def validate_export_paths(root, output, overwrite):
    if output == root or output.is_relative_to(root) or root.is_relative_to(output):
        raise ValueError('raw session and output must be separate')
    if output.exists() and not overwrite:
        raise FileExistsError(output)


def publish_export(staging, output, overwrite):
    if not output.exists():
        staging.rename(output)
        return None
    if not overwrite:
        raise FileExistsError(output)
    backup = output.with_name(output.name + '.backup-' + uuid.uuid4().hex)
    output.rename(backup)
    try:
        staging.rename(output)
    except OSError:
        backup.rename(output)
        raise
    return str(backup)


def numeric_features(row, contract):
    left,right = contract.force_to_dataset(row['observation_force_torque'])
    values = {'observation.state':contract.to_dataset(row['observation_state']),
              'action':contract.to_dataset(row['action']),
              'observation.force_left':left, 'observation.force_right':right}
    if 'observation_grip_force' in row:
        by_side = dict(zip(('left','right'),row['observation_grip_force']))
        values['observation.grip_force'] = [by_side[s] for s in contract.sides]
    return {key:np.asarray(vector,dtype=np.float32) for key,vector in values.items()}


def export_session(root, output, repo_id, *, image_dtype='image', overwrite=False):
    return export_sessions([root],output,repo_id,image_dtype=image_dtype,overwrite=overwrite)


def follow_square_rows(folder, saved_rows, poll_producer, cameras):
    """Yield committed exposures and drain the file after the producer exits."""
    done = False
    with (folder/'frames.jsonl').open('rb') as stream:
        while True:
            position = stream.tell()
            line = stream.readline()
            if line.endswith(b'\n'):
                row = json.loads(line)
                if row['frame_index'] != len(saved_rows) or set(row['images']) != set(cameras):
                    raise ValueError('invalid live frame index or camera set')
                for relative in row['images'].values():
                    if not (folder/relative).resolve().is_relative_to(folder.resolve()):
                        raise ValueError('live image path escapes episode')
                saved_rows.append(row)
                yield row
                continue
            if done:
                if line:
                    raise ValueError('partial frame at end of capture')
                return
            stream.seek(position)
            status = poll_producer()
            if status is None:
                time.sleep(.1)
            elif status:
                raise RuntimeError(f'square capture producer exited with status {status}')
            else:
                done = True


def export_sessions(roots, output, repo_id, *, image_dtype='image', overwrite=False, poll_square_producer=None):
    """Export saved episodes from separate runs of the same task in the supplied order."""
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    roots=[Path(root).resolve() for root in roots]
    if not roots or len(set(roots))!=len(roots):
        raise ValueError('expected a nonempty list without duplicate raw sessions')
    output=Path(output).resolve()
    live = poll_square_producer is not None
    if live and (len(roots) != 1 or image_dtype != "video" or overwrite):
        raise ValueError("live square export requires one source and a new video dataset")
    metadata=None
    episodes=[]
    prepared=[]
    for root in roots:
        validate_export_paths(root,output,overwrite)
        current=json.loads((root/'session.json').read_text())
        if current.get('schema_version')!='micromani_raw_v2':
            raise ValueError('unsupported session')
        if metadata is None:
            metadata=current
            contract=SimContract.from_metadata(metadata['dataContract'])
        for key in ('task','stage','fps','dataContract'):
            if current[key]!=metadata[key]:
                raise ValueError(f'different {key} in {root}')
        if live:
            episode, = current['episodes']
            folder = root/episode['directory']
            if not folder.resolve().is_relative_to(root):
                raise ValueError('episode path escapes session')
            contract.validate_metadata(episode['dataContract'])
            prepared.append((folder, []))
            continue
        saved=[e for e in current['episodes'] if e['status']=='saved']
        if not saved: raise ValueError('no saved episodes')
        if any(e['status'] in ('recording','interrupted') for e in current['episodes']):
            raise ValueError('save or discard unresolved episodes first')
        for episode in saved:
            prepared.append(read_episode(root,episode,current,contract))
            episodes.append({**episode,'rawSession':str(root),'lerobotEpisodeIndex':len(episodes)})
    availability=['observation_grip_force' in r for _,rows in prepared for r in rows]
    if any(availability) and not all(availability): raise ValueError('mixed gripping force availability')
    include_grip=live or all(availability)
    if include_grip:
        for _,rows in prepared:
            for r in rows:
                if min(finite_vector(r['observation_grip_force'],2))<0: raise ValueError('invalid gripping force')
    output.parent.mkdir(parents=True,exist_ok=True)
    staging=output.with_name(output.name+'.staging-'+uuid.uuid4().hex)
    dataset=None
    try:
        video = image_dtype == 'video'
        dataset=LeRobotDataset.create(repo_id=repo_id,fps=metadata['fps'],root=staging,
            robot_type='micromani_isaac',features=contract.features(image_dtype,include_grip=include_grip),use_videos=video,
            image_writer_threads=0 if video else len(contract.camera_keys), metadata_buffer_size=1,
            streaming_encoding=video, encoder_queue_maxsize=4, encoder_threads=1)
        for folder,rows in prepared:
            if live:
                from micromani_square_stream_audit import SquareStreamAudit
                stream_audit = SquareStreamAudit(root.parent, contract.camera_keys)
                rows = follow_square_rows(folder,rows,poll_square_producer,contract.camera_keys)
            for row in rows:
                if live:
                    if min(finite_vector(row['observation_grip_force'],2)) < 0:
                        raise ValueError('invalid live gripping force')
                    if set(row['source_times']) != {'state','force',*contract.camera_keys}:
                        raise ValueError('missing square sensor timestamp')
                frame = numeric_features(row,contract)
                frame['task'] = metadata['task']
                for camera,key in contract.camera_keys.items():
                    height, width, _ = contract.camera_shapes[camera]
                    with Image.open(folder/row['images'][camera]) as img:
                        if img.size != (width, height) or img.mode != 'RGB':
                            raise ValueError(f'expected {width}x{height} RGB image for {camera}')
                        if live:
                            stream_audit.image(camera,img)
                        frame[key] = np.array(img)
                if live:
                    stream_audit.frame(row)
                dataset.add_frame(frame)
            if live:
                terminal = json.loads((root/'session.json').read_text())
                final, = terminal['episodes']
                verdict = json.loads((root.parent/'quality.json').read_text())
                if final['status'] != 'saved' or not verdict['passed'] or final['quality'] != verdict:
                    raise ValueError(f"square trial rejected: {verdict.get('fail_reasons')}")
                checked_folder, checked_rows = read_episode(root,final,terminal,contract)
                if checked_folder != folder or checked_rows != prepared[0][1]:
                    raise ValueError('final session differs from streamed frames')
                episodes.append({**final, 'rawSession':str(root), 'lerobotEpisodeIndex':0})
                stream_audit.report['terminal'] = True
                stream_audit.write()
            dataset.save_episode(parallel_encoding=False)
        dataset.finalize(); dataset=None
        provenance={'dataContract':contract.metadata(),'episodes':episodes,
                    'stage':metadata['stage'],'task':metadata['task'],'fps':metadata['fps']}
        if len(roots)==1:
            provenance['rawSession']=str(roots[0])
        else:
            provenance['rawSessions']=[str(path) for path in roots]
        (staging/'meta/micromani_info.json').write_text(json.dumps(provenance,indent=2,ensure_ascii=False))
        info_path=staging/'meta/info.json'; info=json.loads(info_path.read_text())
        info['dataContract']=contract.metadata(); info_path.write_text(json.dumps(info,indent=2))
        # 逐帧来源与时间偏差独立存储，保留模型 SI 原始力，不伪造硬件校准。
        sidecar=staging/'provenance'; sidecar.mkdir()
        for i,(_,rows) in enumerate(prepared):
            with (sidecar/f'episode_{i:06d}.jsonl').open('w') as fp:
                for row in rows:
                    fp.write(json.dumps({k:v for k,v in row.items() if k!='images'})+'\n')
        loaded=LeRobotDataset(repo_id,root=staging,return_uint8=True)
        expected=sum(len(rows) for _,rows in prepared)
        if len(loaded)!=expected: raise RuntimeError('LeRobot reload frame count mismatch')
        offset=0
        for episode_index,(_,rows) in enumerate(prepared):
            for frame_index,row in enumerate(rows):
                sample=loaded[offset]; offset+=1
                if int(sample['episode_index'])!=episode_index or int(sample['frame_index'])!=frame_index:
                    raise RuntimeError(f'reloaded episode/frame boundary mismatch at {offset-1}')
                for key, vector in numeric_features(row,contract).items():
                    np.testing.assert_array_equal(np.asarray(sample[key]),vector,err_msg=f'frame {offset-1}: {key}')
                for camera,key in contract.camera_keys.items():
                    h,w,c=contract.camera_shapes[camera]
                    if tuple(sample[key].shape)!=(c,h,w): raise RuntimeError(f'reloaded image shape mismatch: {key}')
        report={'frames':expected,'episodes':len(episodes),'reload_verified':True,'source':'isaac_sim'}
        report['verified_numeric_features'] = list(numeric_features(prepared[0][1][0],contract))
        report['decoded_camera_images'] = expected * len(contract.camera_keys)
        (staging/'micromani_validation.json').write_text(json.dumps(report,indent=2))
        backup = publish_export(staging, output, overwrite)
        if backup is not None:
            report['previous_output_backup'] = backup
        return report
    except BaseException:
        if dataset is not None:
            try: dataset.finalize()
            except Exception: pass
        if staging.exists(): shutil.rmtree(staging)
        raise


if __name__=='__main__':
    import argparse
    parser=argparse.ArgumentParser(description=export_sessions.__doc__)
    parser.add_argument('sessions',nargs='+',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--repo-id',required=True)
    args=parser.parse_args()
    print(json.dumps(export_sessions(args.sessions,args.out,args.repo_id,image_dtype='video'),indent=2))
