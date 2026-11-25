"""Assemble a task dataset from verified video batches, without needing the original PNGs."""
import argparse
import filecmp
import json
from pathlib import Path
import shutil
from tempfile import TemporaryDirectory

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from micromani_export_session import validate_export_paths


def read(path):
    return json.loads(path.read_text())


def write(path, value):
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2))


def compare_parquet(source, destination, frame_offset, episode_offset):
    a=pq.read_table(source)
    b=pq.read_table(destination)
    if a.column_names!=b.column_names or len(a)!=len(b):
        raise ValueError('data shard structure changed during merge')
    columns=[c for c in a.column_names if c not in ('index','episode_index')]
    # Native aggregation round-trips through pandas, turning fixed-size vectors into lists.
    restore_schema=False
    for key in columns:
        source_type=a[key].type
        merged_type=b[key].type
        if (pa.types.is_fixed_size_list(source_type) and pa.types.is_list(merged_type)
                and source_type.value_type==merged_type.value_type):
            b=b.set_column(b.schema.get_field_index(key),a.schema.field(key),b[key].cast(source_type))
            restore_schema=True
        if not a[key].equals(b[key]):
            raise ValueError(f'data values changed during merge: {key}')
    if restore_schema:
        pq.write_table(b,destination)
    for key,offset in [('index',frame_offset),('episode_index',episode_offset)]:
        np.testing.assert_array_equal(np.asarray(b[key]),np.asarray(a[key])+offset,err_msg=key)
    return len(a)


def merge_batches(batches, output, repo_id):
    from lerobot.datasets.aggregate import aggregate_datasets
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    batches=[Path(b).resolve() for b in batches]
    output=Path(output).resolve()
    if not batches or len(set(batches))!=len(batches):
        raise ValueError('empty or duplicate input batches')
    episodes=[]; raw_seen=set(); descriptions=[]; offsets=[]
    expected=None; frame_count=0
    for batch in batches:
        validate_export_paths(batch,output,overwrite=False)
        proof=read(batch/'micromani_validation.json')
        info=read(batch/'meta/micromani_info.json')
        if not proof['reload_verified'] or len(info['episodes'])!=proof['episodes']:
            raise ValueError(f'incomplete batch verification: {batch}')
        header={key:info.get(key) for key in ('dataContract','task','stage','fps')}
        offsets.append((frame_count,len(episodes)))
        n=0
        for i,entry in enumerate(info['episodes']):
            raw=Path(entry.get('rawSession') or info['rawSession'])
            identity=(str(raw.resolve()),entry['index'])
            if identity in raw_seen:
                raise ValueError(f'duplicate raw episode: {identity}')
            raw_seen.add(identity)
            if any(header[key] is None for key in ('task','stage','fps')):
                source=read(raw/'session.json')
                header.update({key:source[key] for key in ('task','stage','fps')})
            if entry.get('lerobotEpisodeIndex',i)!=i:
                raise ValueError(f'episode order mismatch: {batch}')
            episodes.append({**entry,'rawSession':str(raw),'lerobotEpisodeIndex':len(episodes),
                             'sourceDataset':str(batch),'sourceDatasetEpisodeIndex':i})
            n+=entry['frames']
        if n!=proof['frames']:
            raise ValueError(f'batch frame count mismatch: {batch}')
        if expected is not None and header!=expected:
            raise ValueError('different task, stage, fps or data contract across batches')
        expected=header
        descriptions.append(info)
        frame_count+=n
    output.parent.mkdir(parents=True,exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as temp:
        stage=Path(temp)/'dataset'
        ids=[f'local/batch_{i}' for i in range(len(batches))]
        aggregate_datasets(ids,repo_id,roots=batches,aggr_root=stage,
                           concatenate_videos=False,concatenate_data=False)
        info=read(stage/'meta/info.json')
        info['dataContract']=expected['dataContract']
        write(stage/'meta/info.json',info)
        write(stage/'meta/micromani_info.json',{**expected,'episodes':episodes})
        (stage/'provenance').mkdir()
        for entry in episodes:
            i=entry['sourceDatasetEpisodeIndex'];j=entry['lerobotEpisodeIndex']
            src=Path(entry['sourceDataset'])/'provenance'/f'episode_{i:06d}.jsonl'
            shutil.copyfile(src,stage/'provenance'/f'episode_{j:06d}.jsonl')
        verified_files=0
        cameras=[k for k,v in info['features'].items() if v['dtype']=='video']
        if not cameras:
            raise ValueError('expected video batches')
        for cam in cameras:
            inputs=[p for batch in batches for p in sorted((batch/'videos'/cam).rglob('*.mp4'))]
            videos=sorted((stage/'videos'/cam).rglob('*.mp4'))
            for src,dst in zip(inputs,videos,strict=True):
                if not filecmp.cmp(src,dst,shallow=False):
                    raise ValueError(f'video contents changed for {cam}')
                verified_files+=1
        inputs=[(p,offset) for batch,offset in zip(batches,offsets)
                for p in sorted((batch/'data').rglob('*.parquet'))]
        shards=sorted((stage/'data').rglob('*.parquet'))
        verified_rows=sum(compare_parquet(src,dst,*offset) for (src,offset),dst in zip(inputs,shards,strict=True))
        merged=LeRobotDataset(repo_id,root=stage,return_uint8=True)
        if len(merged)!=frame_count or verified_rows!=frame_count or info['total_episodes']!=len(episodes):
            raise ValueError('merged episode or frame count mismatch')
        # Index translation is checked on every row above; also decode each episode boundary.
        for repo,batch,meta,(base_frame,base_ep) in zip(ids,batches,descriptions,offsets):
            source=LeRobotDataset(repo,root=batch,return_uint8=True)
            start=0
            for i,ep in enumerate(meta['episodes']):
                for frame in sorted({0,ep['frames']-1}):
                    old=source[start+frame];new=merged[base_frame+start+frame]
                    if int(new['episode_index'])!=base_ep+i or int(new['frame_index'])!=frame:
                        raise ValueError('decoded episode boundary mismatch')
                    for key in cameras:
                        np.testing.assert_array_equal(old[key],new[key],err_msg=key)
                start+=ep['frames']
        report=dict(frames=frame_count,episodes=len(episodes),reload_verified=True,source='isaac_sim',
                    verified_video_files=verified_files,verified_data_rows=verified_rows,
                    source_batches=[str(p) for p in batches])
        write(stage/'micromani_validation.json',report)
        stage.rename(output)
    return report


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batches',nargs='+',type=Path)
    parser.add_argument('--out',type=Path,required=True)
    parser.add_argument('--repo-id',required=True)
    args=parser.parse_args()
    print(json.dumps(merge_batches(args.batches,args.out,args.repo_id),indent=2))
