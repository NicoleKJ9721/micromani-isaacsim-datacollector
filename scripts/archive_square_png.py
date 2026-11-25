"""Archive or restore all original PNG frames of one square collection episode via lossless RGB video."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import tempfile

import av
import numpy as np
import PIL
from PIL import Image


def archive(raw,out):
    episodes=json.loads((raw/'session.json').read_text())['episodes']
    if len(episodes)!=1 or episodes[0]['status'] not in ('saved','interrupted'):
        raise ValueError('select one finished capture session for archiving')
    e=episodes[0]
    src=raw/e['directory']
    rows=[json.loads(l) for l in (src/'frames.jsonl').read_text().splitlines()]
    if len(rows)!=e['frames'] or not rows:
        raise ValueError('recorded frame count differs from session metadata')
    stats={}
    for cam in rows[0]['images']:
        filename=out/(cam+'.mkv')
        originals=[]
        with av.open(str(filename),'w') as container:
            stream=container.add_stream('libx264rgb',rate=30)
            with Image.open(src/rows[0]['images'][cam]) as im:stream.width,stream.height=im.size
            stream.pix_fmt='rgb24'
            stream.codec_context.thread_count=1
            stream.options={'crf':'0','preset':'fast'}
            for i,row in enumerate(rows):
                content=(src/row['images'][cam]).read_bytes()
                originals.append(dict(sha256=hashlib.sha256(content).hexdigest(),bytes=len(content)))
                with Image.open(io.BytesIO(content)) as img: arr=np.array(img)
                frame=av.VideoFrame.from_ndarray(arr,format='rgb24');frame.pts=i
                for packet in stream.encode(frame):container.mux(packet)
            for packet in stream.encode():container.mux(packet)
        restored=0
        with av.open(str(filename)) as c:
            for i,frame in enumerate(c.decode(video=0)):
                rgb=frame.to_ndarray(format='rgb24')
                buf=io.BytesIO();Image.fromarray(rgb).save(buf,format='PNG',compress_level=1)
                if hashlib.sha256(buf.getvalue()).hexdigest()!=originals[i]['sha256']:
                    raise ValueError((cam,i,'original PNG byte mismatch'))
                restored+=1
        if restored!=len(originals):raise ValueError((cam,restored,len(originals)))
        (out/(cam+'.sha256')).write_text(''.join(f"{v['sha256']}  {r['images'][cam]}\n" for v,r in zip(originals,rows)))
        stats[cam]=dict(restored_png_files=restored,png_bytes=sum(v['bytes'] for v in originals),archive_bytes=filename.stat().st_size)
        print(cam,stats[cam],flush=True)
    report=dict(source=str(raw.resolve()),codec='libx264rgb',pillow_version=PIL.__version__,pyav_version=av.__version__,png_compress_level=1,
                frames=len(rows),per_camera=stats,restored_png=sum(v['restored_png_files'] for v in stats.values()),
                source_png_bytes=sum(v['png_bytes'] for v in stats.values()),archive_video_bytes=sum(v['archive_bytes'] for v in stats.values()))
    (out/'check.json').write_text(json.dumps(report,indent=2)); print(report,flush=True)


def restore(archive, output):
    meta=json.loads((archive/'check.json').read_text())
    count=0
    for camera,info in meta['per_camera'].items():
        camera_dir=output/'images'/camera
        camera_dir.mkdir(parents=True)
        original=(archive/(camera+'.sha256')).read_text().splitlines()
        if len(original)!=info['restored_png_files']:
            raise ValueError(f'wrong source manifest length for {camera}')
        with av.open(str(archive/(camera+'.mkv'))) as video:
            n=0
            for n,frame in enumerate(video.decode(video=0),1):
                name=f'{n-1:06d}.png'
                content=io.BytesIO()
                Image.fromarray(frame.to_ndarray(format='rgb24')).save(content,format='PNG',compress_level=1)
                data=content.getvalue()
                digest,expected_name=original[n-1].split('  ',1)
                if expected_name!=f'images/{camera}/{name}' or hashlib.sha256(data).hexdigest()!=digest:
                    raise ValueError(f'PNG restore mismatch at {camera}/{name}')
                (camera_dir/name).write_bytes(data)
            if n!=len(original):raise ValueError(f'truncated source video for {camera}')
            count+=n
    return count



if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation',choices=('archive','restore'))
    parser.add_argument('source',type=Path)
    parser.add_argument('destination',type=Path)
    args=parser.parse_args()
    if args.destination.exists():
        parser.error(f'destination already exists: {args.destination}')
    args.destination.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(dir=args.destination.parent) as temp:
        staged=Path(temp)/'result'
        staged.mkdir()
        if args.operation=='archive':
            archive(args.source,staged)
        else:
            print('restored',restore(args.source,staged),'byte-verified PNGs')
        staged.rename(args.destination)
