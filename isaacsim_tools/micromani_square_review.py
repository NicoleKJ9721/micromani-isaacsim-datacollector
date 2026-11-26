"""Review all five synchronized camera streams at square-insertion events."""
import argparse
import json
import random
from pathlib import Path
import tempfile

from PIL import Image, ImageDraw, ImageOps


def select_frames(phases):
    if not phases:
        raise ValueError('empty recording')
    result={'start':0}
    def last(phase, before):
        return next((i for i in range(before-1,-1,-1) if phases[i]==phase),None)

    lift=last('lift',len(phases))
    close=last('close',lift if lift is not None else len(phases))
    if close is not None:
        result['closed' if lift is not None else 'last recorded close']=close
    release=last('release',len(phases))
    inserted=last('insert',release if release is not None else len(phases))
    if inserted is not None:
        if release is not None:
            aligned=last('align',inserted)
            if aligned is not None:
                result['aligned']=aligned
            result['inserted']=inserted
        else:
            result['last recorded insert']=inserted
    if phases[-1]=='return_home':
        result['end']=len(phases)-1
    elif len(phases)-1 not in result.values():
        result['last recorded '+phases[-1]]=len(phases)-1
    return result


def review(raw,output):
    meta=json.loads((raw/'session.json').read_text())
    episode,=meta['episodes']
    if episode['status']!='saved':
        raise ValueError('review a saved square-task episode')
    folder=raw/episode['directory']
    public=[json.loads(line) for line in (folder/'frames.jsonl').read_text().splitlines()]
    expert=[json.loads(line) for line in (folder/'expert.jsonl').read_text().splitlines()]
    if len(public)!=len(expert) or len(public)!=episode['frames']:
        raise ValueError('incomplete paired recording')
    selection=select_frames([r['phase'] for r in expert])
    cameras=('global','left_wrist','right_wrist','microscope','microscope_roi')
    output.parent.mkdir(parents=True,exist_ok=True)
    if output.exists():
        raise FileExistsError(output)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        dest=Path(tmp)/'frames'
        dest.mkdir()
        report={}
        for label,i in selection.items():
            row=public[i]
            t=row['simulation_time']
            stamps=row['source_times']
            if (expert[i]['frame_index']!=i or row['frame_index']!=i or abs(expert[i]['sim_time_s']-t)>1e-6
                    or any(abs(stamps[c]-t)>1e-6 for c in (*cameras,'state','force'))):
                raise ValueError(f'unsynchronized review frame {i}')
            sheet=Image.new('RGB',(1440,755),(23,24,26))
            draw=ImageDraw.Draw(sheet)
            loads=[1000*x for x in row['finger_contact_n'][:2]]
            draw.text((12,9),f"{label}   |   phase {expert[i]['phase']}   |   frame {i}   |   "
                      f"{row['timestamp']:.3f} s   |   left finger contacts {loads[0]:.2f}, {loads[1]:.2f} mN",
                      fill='white')
            for k,cam in enumerate(cameras):
                col,band=k%3,k//3
                x,y=480*col,32+358*band
                with Image.open(folder/row['images'][cam]) as src:
                    panel=ImageOps.contain(src,(480,325),Image.Resampling.LANCZOS)
                    sheet.paste(panel,(x+(480-panel.width)//2,y+(325-panel.height)//2))
                draw.text((x+12,y+328),cam,fill='white')
            name=f"{i:06d}_{label.replace(' ','_')}.png"
            sheet.save(dest/name)
            report[label]={'frame':i,'phase':expert[i]['phase'],'simulation_time_s':t,'source_times':stamps,
                           'finger_loads_mN':loads,'source_images':{c:row['images'][c] for c in cameras},'sheet':name}
        manifest=dict(source=str(raw.resolve()),outcome=episode['outcome'],frames=report,
                      seed=episode.get('randomization',{}).get('seed'),
                      accepted=episode.get('quality',{}).get('counted_as_accepted_demonstration',False))
        (dest/'keyframes.json').write_text(json.dumps(manifest,indent=2))
        dest.rename(output)
    print(f'{len(selection)} synchronized review images in {output}')
    return manifest


def sample_batch(report):
    trials=sorted((row for row in report['trials'] if row['accepted']),key=lambda row:row['seed'])
    if len(trials)<3:
        raise ValueError('batch review requires three accepted demonstrations')
    return random.Random(f"T3-review-{report['batch']}").sample(trials,3)


def review_batch(report_path,output):
    report=json.loads(report_path.read_text())
    selected=sample_batch(report)
    if output.exists():
        raise FileExistsError(output)
    output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        dest=Path(tmp)/'keyframes'
        dest.mkdir()
        index=[]
        for row in selected:
            seed=row['seed']
            manifest=review(Path(row['trial'])/'raw',dest/str(seed))
            if (manifest['seed']!=seed or manifest['outcome']!='success' or not manifest['accepted']
                    or set(manifest['frames'])!={'start','closed','aligned','inserted','end'}):
                raise ValueError(f'incomplete formal demonstration in batch review: {seed}')
            index.append(dict(seed=seed,manifest=f'{seed}/keyframes.json'))
        (dest/'selection.json').write_text(json.dumps(dict(batch=report['batch'],trials=index),indent=2))
        dest.rename(output)



if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source',type=Path)
    parser.add_argument('--batch',action='store_true',help='draw three formal successes from a square batch report.json')
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    if args.batch:
        review_batch(args.source,args.output)
    else:
        review(args.source,args.output)
