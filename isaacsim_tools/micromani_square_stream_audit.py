"""Check timing, finger loads and five RGB thumbnails as each exposure is exported."""
import json

import numpy as np
from PIL import Image, ImageChops
from micromani_sim_contract import finite_vector


class SquareStreamAudit:
    def __init__(self, trial, cameras):
        self.path = trial/'live_stream_check.json'
        self.previous = {}
        self.report = dict(frame_count=0, decoded_images=0, first_bilateral_frame=None,
                           max_source_skew_s=0., last_sim_time_s=None, load_peak_mN=[0.]*4,
                           distinct_adjacent_thumbnails=dict.fromkeys(cameras, 0))

    def image(self, name, image):
        thumb = image.resize((64,48), Image.Resampling.BOX)
        if not any(lo < hi for lo,hi in thumb.getextrema()):
            raise ValueError(f'uniform frame from {name} at index {self.report["frame_count"]}')
        if name in self.previous and ImageChops.difference(self.previous[name],thumb).getbbox():
            self.report['distinct_adjacent_thumbnails'][name] += 1
        self.previous[name] = thumb
        self.report['decoded_images'] += 1

    def frame(self, row):
        report = self.report
        i = report['frame_count']
        t = row['simulation_time']
        if i and abs(t-report['last_sim_time_s']-1/30) > 1e-6:
            raise ValueError(f'simulation clock gap at frame {i}')
        skew = max(abs(v-t) for v in row['source_times'].values())
        if not np.isfinite(skew) or skew > 1e-6:
            raise ValueError(f'unsynchronized square sensor at frame {i}')
        contacts = finite_vector(row['finger_contact_n'],4)
        pairs = contacts[:2],contacts[2:]
        if min(contacts)<0 or [min(pair)>1e-5 for pair in pairs]!=row['grip_bilateral_contact']:
            raise ValueError(f'inconsistent finger contacts at frame {i}')
        np.testing.assert_allclose(row['observation_grip_force'], [np.mean(pair) for pair in pairs],
                                   rtol=0, atol=1e-12)
        if row['grip_bilateral_contact'][0] and report['first_bilateral_frame'] is None:
            report['first_bilateral_frame'] = i
        report.update(frame_count=i+1, last_sim_time_s=t, max_source_skew_s=max(skew,report['max_source_skew_s']),
                      load_peak_mN=np.maximum(report['load_peak_mN'], np.asarray(contacts)*1000).tolist())
        if i % 30 == 0:
            self.write()

    def write(self):
        temp = self.path.with_suffix('.tmp')
        temp.write_text(json.dumps(self.report, indent=2))
        temp.replace(self.path)
