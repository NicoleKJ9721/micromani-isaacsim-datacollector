"""Independently measure final relative travel in the moving sleeve-side camera."""
import json
from pathlib import Path
import cv2
import numpy as np
from flange_travel import FlangeTravel
from right_notch import Notch


def verify_right_view(episode, rows, records):
    seed = next(i for i in reversed(range(len(records))) if records[i]['phase']=='feed')
    registration = [s for s in records[:seed] if s['phase']=='register']
    centers = {s['part']:np.array(s['estimate'][:3]) for s in registration}
    register_files = sorted(episode.glob('register_*.json'))
    camera = json.loads(register_files[len(registration)//2-1].read_text())['calib']['right_wrist']
    transform, focal = np.array(camera[0]), camera[1]
    seed = records[seed]
    first = seed['reference_frame']
    def rgb(i):
        return cv2.cvtColor(cv2.imread(str(episode/'right_wrist'/f'{i:05d}.jpg')),cv2.COLOR_BGR2RGB)
    image = rgb(first)
    notch = Notch(image,transform,focal,centers['gold'])
    flange = FlangeTravel(image,transform,focal,centers['sleeve'])
    result = []
    end = [s for s in records if s['phase']=='hold']
    held = [s for s in rows if s['phase']=='Hold insertion']
    assert len(end)==len(held)>=36
    for raw, calibrated in zip(held,end):
        image = rgb(raw['i'])
        shift = flange.travel(image,0,.00065,min_travel=-.00065)
        assert shift and shift[1]<29 and shift[2]>1.5,'right wrist flange unavailable'
        # Other views select the search area only. The result is the measured pixel motion.
        search = seed['gap_m']+calibrated['depth_m']-shift[0]
        gold = notch.travel(image,search)
        assert gold and gold[1]<.00006,'right wrist notch unavailable'
        depth = gold[0]+shift[0]-seed['gap_m']
        assert abs(depth-calibrated['depth_m'])<.00010,'independent right-wrist depth disagrees'
        assert abs(depth-.0014)<.00010,'independent right-wrist depth outside hold tolerance'
        result.append(1000*depth)
    return [min(result),max(result)]
