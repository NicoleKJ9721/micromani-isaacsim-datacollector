"""Read a transported one-episode training dataset, optionally comparing every frame to its raw PNG."""
import argparse
import json
from pathlib import Path
import sys

import av
import numpy as np
import pyarrow.parquet as pq
from PIL import Image, ImageChops, ImageStat

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'isaacsim_tools'))
from micromani_export_session import numeric_features
from micromani_sim_contract import SimContract


def verify(dataset, raw=None):
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    meta = json.loads((dataset/'meta/micromani_info.json').read_text())
    episode, = meta['episodes']
    contract = SimContract.from_metadata(meta['dataContract'])
    records = (dataset/'provenance/episode_000000.jsonl').read_text().splitlines()
    rows = [json.loads(line) for line in records]
    parquet, = (dataset/'data').rglob('*.parquet')
    table = pq.read_table(parquet).to_pylist()
    loaded = LeRobotDataset('local/square_readback',root=dataset,return_uint8=True,video_backend='pyav')
    n = len(rows)
    if not n or n != episode['frames'] or n != len(loaded) or n != len(table):
        raise ValueError('training frame counts differ')
    for i in {0,n//2,n-1}:
        sample = loaded[i]
        for cam,key in contract.camera_keys.items():
            h,w,c = contract.camera_shapes[cam]
            if int(sample['frame_index']) != i or tuple(sample[key].shape) != (c,h,w):
                raise ValueError(f'LeRobot sample mismatch at {i}, {cam}')
    for i,(row,sample) in enumerate(zip(rows,table,strict=True)):
        if (row['frame_index'] != i or sample['frame_index'] != i or sample['episode_index'] != 0
                or abs(sample['timestamp']-row['timestamp']) > 1e-5):
            raise ValueError(f'index/timestamp mismatch at frame {i}')
        for key,expected in numeric_features(row,contract).items():
            np.testing.assert_array_equal(np.asarray(sample[key],dtype=np.float32),expected)
    if raw is not None:
        source = [json.loads(line) for line in (raw/'frames.jsonl').read_text().splitlines()]
        if [{k:v for k,v in r.items() if k!='images'} for r in source] != rows:
            raise ValueError('PNG frame metadata differs from training provenance')
    views = {}
    for cam,key in contract.camera_keys.items():
        file, = (dataset/'videos'/key).rglob('*.mp4')
        h,w,_ = contract.camera_shapes[cam]
        errors = []
        max_skew = 0.
        with av.open(str(file)) as container:
            stream, = container.streams.video
            stream.codec_context.thread_count = 2
            for i,(frame,row) in enumerate(zip(container.decode(stream),rows,strict=True)):
                skew = abs(float(frame.pts*frame.time_base)-row['timestamp'])
                if (frame.height,frame.width)!=(h,w) or skew >= 1e-6:
                    raise ValueError(f'video size or timestamp mismatch at {cam} frame {i}')
                max_skew = max(skew,max_skew)
                if raw is not None:
                    image = (raw/source[i]['images'][cam]).resolve()
                    if not image.is_relative_to(raw.resolve()):
                        raise ValueError('PNG path escapes raw episode')
                    with Image.open(image) as png:
                        if png.mode!='RGB' or png.size!=(w,h):
                            raise ValueError(f'invalid source PNG at {cam} frame {i}')
                        diff = ImageChops.difference(png,frame.to_image())
                        errors.append(float(np.linalg.norm(ImageStat.Stat(diff).rms)/np.sqrt(3)))
        views[cam] = dict(decoded=n,max_pts_skew_s=max_skew)
        if errors:
            views[cam].update(worst_frame=int(np.argmax(errors)),peak_rgb_rmse=max(errors),
                              median_rgb_rmse=float(np.median(errors)),p95_rgb_rmse=float(np.percentile(errors,95)))
    return dict(frames=n, decoded_images=n*len(views), cameras=views, compared_to_png=raw is not None)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('dataset',type=Path)
    parser.add_argument('--raw-episode',type=Path)
    args=parser.parse_args()
    print(json.dumps(verify(args.dataset.resolve(),args.raw_episode),indent=2))
