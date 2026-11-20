"""Continue an existing feed using the same pre-contact image references and wrench baseline."""
import json
from pathlib import Path
import numpy as np
from PIL import Image
from flange_travel import FlangeTravel, Notch
from feed_track import RimTravel

def final_feed(state,move,hold,observe,calib,out):
    packets=[json.loads(line) for line in (out/'sensors.jsonl').read_text().splitlines()]
    history=[json.loads(line) for line in (out/'vision_control.jsonl').read_text().splitlines()]
    seed=next(row for row in reversed(history) if row['phase']=='feed')
    ref=seed.get('reference_frame',next(x['i'] for x in packets if x['phase']=='Force baseline')-1)
    baseline=np.median([[r['wrist'][n]['wrench'] for n in ('left_wrist','right_wrist')] for r in packets if ref<r['i']<=ref+12 and r['phase']=='Force baseline'],axis=0)
    gap=seed['gap_m']
    estimates={s:next(row['estimate'][:3] for row in reversed(history) if row['phase']=='register' and row['part']==s) for s in ('sleeve','gold')}
    read=lambda n:np.asarray(Image.open(out/n/f'{ref:05d}.jpg').convert('RGB'))
    reg_count=sum(row['phase']=='register' for row in history)//2
    archived=json.loads(sorted(out.glob('register_*.json'))[reg_count-1].read_text())['calib']
    reference_cameras={n:(np.array(m),f) for n,(m,f) in archived.items()}
    cams={n:reference_cameras[n] for n in ('left_wrist','global')}
    gauges={n:FlangeTravel(read(n),*c,estimates['sleeve']) for n,c in cams.items()}
    gold=RimTravel(read('left_wrist'),*cams['left_wrist'],estimates['gold'],'gold')
    right_camera=reference_cameras['right_wrist']
    right_ref=read('right_wrist')
    right_notch=Notch(right_ref,*right_camera,estimates['gold'])
    right_flange=FlangeTravel(right_ref,*right_camera,estimates['sleeve'])
    grip_baseline={s:np.median([r['grip'][s]['grip_force_n'] for r in packets if ref<r['i']<=ref+12]) for s in ('left','right')}
    previous=[h for h in history if h['phase'] in ('feed','flange_feed')]
    hint=float(previous[-1]['depth_m']+gap)
    with (out/'vision_control.jsonl').open('a',buffering=1) as log:
        recent=[]
        def measurement(tag):
            nonlocal hint
            if tag=='flange_feed':
                recent.clear()
                for _ in range(5):
                    hold('Optical feed check',1)
                    recent.append(observe()[0])
            else:
                recent.append(observe()[0])
                del recent[:-5]
            _,ft,grip=observe()
            imgs={n:np.mean([f[n] for f in recent],axis=0).astype('uint8') for n in recent[0]}
            if not all(g['bilateral_contact'] for g in grip.values()):raise RuntimeError('lost grip during final feed')
            if np.max(np.linalg.norm((ft-baseline)[:,:3],axis=1))>.065:raise RuntimeError('wrist load above feed limit')
            ranges={n:g.travel(imgs[n],hint,.00050) for n,g in gauges.items()}
            if any(v is None or v[1]>29 or v[2]<1.5 for v in ranges.values()):raise RuntimeError('ambiguous flange contour in stationary camera')
            d=gold.travel(imgs['left_wrist'])
            if d is None or abs(d[0])>.00018:raise RuntimeError('gold tracking lost or movement exceeds 0.18 mm')
            if any(not .65*grip_baseline[s] < grip[s]['grip_force_n'] < 1.8*grip_baseline[s] for s in ('left','right')):
                raise RuntimeError('finger load differs substantially from its free holding load')
            depths=np.array([r[0]-d[0]-gap for r in ranges.values()])
            if np.ptp(depths)>.00010:raise RuntimeError('flange contours disagree by over 0.10 mm')
            right_shift=right_flange.travel(imgs['right_wrist'],0,.00065,min_travel=-.00065)
            if right_shift is None or right_shift[1]>29 or right_shift[2]<1.5:
                raise RuntimeError('sleeve flange unclear in right wrist')
            right=right_notch.travel(imgs['right_wrist'],gap+depths.mean()-right_shift[0])
            if right is None or right[1]>.00006:raise RuntimeError('gold notch unclear in right wrist')
            right_depth=right[0]+right_shift[0]-gap
            values={n:float(v) for n,v in zip(ranges,depths)}
            values['right_wrist']=right_depth
            depths=np.array(list(values.values()))
            if np.ptp(depths)>.00010:raise RuntimeError('right-wrist relative travel disagrees with stationary views')
            hint=float(np.mean([v[0] for v in ranges.values()]))
            depth=float(np.mean(depths))
            log.write(json.dumps(dict(phase=tag,depth_m=depth,per_view_depth_m=values,gold_travel_m=d[0],gap_m=gap,reference_frame=ref))+'\n')
            return depth,depths,float(d[0])
        step_history=[]
        for j in range(110):
            depth,values,drift=measurement('flange_feed')
            if abs(drift)>.000065:
                still=[]
                for _ in range(8):
                    hold('Inspect grip stability',1)
                    depth,values,delta=measurement('settle')
                    still.append([depth,delta])
                if np.max(np.ptp(still,axis=0))>.000035:
                    raise RuntimeError('continuing relative slip while both arms are stopped')
            step_history.append(depth)
            if len(step_history)>4 and step_history[-1]-step_history[-5]<.000020 and abs(depth-.0014)>.00005:
                raise RuntimeError('optical relative insertion has stopped advancing')
            if np.max(abs(values-.0014))<.00007 and abs(depth-.0014)<.000035:break
            error=.0014-depth
            if error<-.00007:raise RuntimeError('visual depth exceeds target')
            limit=.00012 if depth<-.00015 else (.000025 if depth<.00020 else (.000065 if depth<.00090 else .000025))
            if abs(drift)>.000065:limit=min(limit,.000025)
            target=state().copy();target[7]+=np.clip(error,-.000035,limit)
            move('Horizontal insertion',target,.22)
        else:raise RuntimeError('final feed failed to settle on visual depth')
        for _ in range(36):
            hold('Hold insertion',1);depth,values,_=measurement('hold')
            if np.max(abs(values-.0014))>.00010:raise RuntimeError('visual depth changed during hold')
    return depth
