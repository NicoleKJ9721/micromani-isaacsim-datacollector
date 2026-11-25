"""Render synchronized microscope and global views at square-insertion review events."""
import argparse
import json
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
    cameras=('microscope','microscope_roi','global')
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
            sheet=Image.new('RGB',(1440,405),(23,24,26))
            draw=ImageDraw.Draw(sheet)
            loads=[1000*x for x in row['finger_contact_n'][:2]]
            draw.text((12,9),f"{label}   |   phase {expert[i]['phase']}   |   frame {i}   |   "
                      f"{row['timestamp']:.3f} s   |   left finger contacts {loads[0]:.2f}, {loads[1]:.2f} mN",
                      fill='white')
            for k,cam in enumerate(cameras):
                with Image.open(folder/row['images'][cam]) as src:
                    panel=ImageOps.contain(src,(480,340),Image.Resampling.LANCZOS)
                    sheet.paste(panel,(k*480+(480-panel.width)//2,35+(340-panel.height)//2))
                draw.text((k*480+12,382),cam,fill='white')
            name=f"{i:06d}_{label.replace(' ','_')}.png"
            sheet.save(dest/name)
            report[label]={'frame':i,'phase':expert[i]['phase'],'simulation_time_s':t,'source_times':stamps,
                           'finger_loads_mN':loads,'source_images':{c:row['images'][c] for c in cameras},'sheet':name}
        (dest/'keyframes.json').write_text(json.dumps({'source':str(raw.resolve()),'outcome':episode['outcome'],
                                                       'frames':report},indent=2))
        dest.rename(output)
    print(f'{len(selection)} synchronized review images in {output}')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('raw',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    review(args.raw,args.output)
