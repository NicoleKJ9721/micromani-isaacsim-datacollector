"""Accept a one-take three-camera episode only on force and visible-motion evidence."""
import json,sys,hashlib,ast
from pathlib import Path
import numpy as np
from PIL import Image
p=Path(sys.argv[1])
controller=Path(__file__).resolve().parent/'controller'
sys.path.insert(0,str(controller))
src=p.with_name(p.name+'_source')
if not src.is_dir():src=controller
raw=list(map(json.loads,(p/'sensors.jsonl').read_text().splitlines()))
vision=list(map(json.loads,(p/'vision_control.jsonl').read_text().splitlines()))
done=json.loads((p/'completed.json').read_text());assert done['frames']==len(raw)
three={'global','left_wrist','right_wrist'}
for j,r in enumerate(raw):
    assert j==r['i'] and set(r['stamps'])==three
    assert max(abs(t-r['t']) for t in r['stamps'].values())<1e-6
    if j:assert abs(r['t']-raw[j-1]['t']-1/30)<1e-6
    for w in r['wrist'].values():
        assert len(w['wrench'])==6 and np.isfinite(w['wrench']).all() and not w['saturated']
    for g in r['grip'].values():assert np.isfinite(g['finger_contact_n']).all()
    if r['phase']=='Table observation':assert max(g['grip_force_n'] for g in r['grip'].values())<1e-5
phases=list(dict.fromkeys(x['phase'] for x in raw))
required=['Table observation','Parallel approach','Parallel descent','Parallel clamp','Parallel lift','Turn both horizontal','Face parts','Horizontal insertion','Hold insertion']
order=[phases.index(k) for k in required];assert order==sorted(order)
hold=[r['depth_m'] for r in vision if r['phase']=='hold']
assert len(hold)>=36 and all(abs(d-.0014)<.00010 for d in hold)
contact_fraction={}
for side,kind in [('left','gold'),('right','sleeve')]:
    start=next(i for i,r in enumerate(raw) if r['phase']=='Check both grasps')
    g=[r['grip'][side]['bilateral_contact'] for r in raw[start:]]
    contact_fraction[side]=sum(g)/len(g)
    assert sum(g)/len(g)>.995 and all(g[-36:])
opts={}
unique={}
for n in sorted(three):
    files=sorted((p/n).glob('*.jpg'));assert len(files)==len(raw) and files[-1].stem==f'{len(raw)-1:05d}'
    for i in np.linspace(0,len(files)-1,27).astype(int):
        with Image.open(files[i]) as im:assert im.size==(640,480) and np.asarray(im).std()>2
    opts[n]=len(files)
    unique[n]=len({hashlib.sha256(f.read_bytes()).digest() for f in files})
bad={'get_world_poses','get_local_poses','set_world_poses','get_depth','get_pointcloud','get_contact_force_matrix','get_object_pose'}
for f in src.glob('*.py'):
    text=f.read_text();assert '/World/TableParts' not in text
    tree=ast.parse(text);assert not any(isinstance(k,ast.Call) and isinstance(k.func,ast.Attribute) and k.func.attr in bad for k in ast.walk(tree)),f.name
out=dict(frames=len(raw),seconds=len(raw)/30,fps=30,images=opts,distinct_encoded_images=unique,optical_depth_range_mm=[min(hold)*1000,max(hold)*1000],
        source='three native simulated RGB streams, simulated wrist joint-reaction wrenches and finger contact forces',table_scene=done.get('table_scene', 'outputs/sync_supply/layout.usda'),simulator_object_poses_read=False,
        test='stable visual relative travel and persistent finger contacts',review_annotations=len(list(p.glob('review_*/pixels.json'))))
stable=[r for r in vision if r['phase']=='hold']
assert len(stable)==len([r for r in raw if r['phase']=='Hold insertion'])
assert all({'global','left_wrist'} <= set(r['per_view_depth_m']) <= three for r in stable)
view_ranges={n:[min(r['per_view_depth_m'][n] for r in stable)*1000,max(r['per_view_depth_m'][n] for r in stable)*1000] for n in stable[-1]['per_view_depth_m']}
assert all(np.max(np.abs(np.array(v)-1.4))<=0.10 for v in view_ranges.values())
feed=[r for r in raw if r['phase'] in ('Horizontal insertion','Hold insertion','Optical feed check','Inspect grip stability')]
pre=[r for r in raw if r['phase']=='Force baseline']
assert len(pre)>=12
delta={}
for n in ('left_wrist','right_wrist'):
    ref=np.median([r['wrist'][n]['wrench'][:3] for r in pre],axis=0)
    delta[n]=max(np.linalg.norm(r['wrist'][n]['wrench'][:3]-ref) for r in feed)
    assert delta[n]<=.065,(n,delta[n])
out.update(optical_target_mm=1.4,hold_frames=len(stable),hold_per_view_range_mm=view_ranges,
    hold_max_intercamera_difference_mm=max(np.ptp(list(r['per_view_depth_m'].values()))*1000 for r in stable),
    max_observed_gold_axial_motion_mm=max(abs(r['gold_travel_m'])*1000 for r in vision if 'gold_travel_m' in r),
    feed_peak_wrist_force_delta_N=delta,finger_bilateral_contact_fraction_from_pick_check=contact_fraction,
    phases_start_seconds={name:round(next(r['i'] for r in raw if r['phase']==name)/30,3) for name in phases})
from sync_metrics import measure_overlap
out['measured_sync']=measure_overlap(raw)
from audit_third_view import verify_right_view
out['independent_right_wrist_depth_range_mm']=verify_right_view(p,raw,vision)
(p/'verified.json').write_text(json.dumps(out,indent=2));print('VERIFIED',out)
