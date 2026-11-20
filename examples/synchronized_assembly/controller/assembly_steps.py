"""Horizontal assembly stages. The controller receives only RGB/force feedback and camera calibration."""
import json
import numpy as np
from optical_centers import wrist_translation
from feed_track import RimTravel
from sensor_review import recover
from micromani_robot_calibration import tcp,frames
def assemble(state,move,hold,observe,calib,out):
    def qnow():return state().copy()
    def cmd(phase,indices,values,sec):
        t=qnow();t[indices]=values;move(phase,t,sec)
    cmd('Lift sleeve clear',[9],[.001],.65)
    cmd('Retract right',[7,8],[.001,.049],.9)
    cmd('Turn sleeve horizontal',[12],[0.],1.)
    cmd('Face parts',[0,1,2,7,8,9],[.019,.023,.029,.017,.023,.029],1.)
    return insert(state,move,hold,observe,calib,out)
def insert(state,move,hold,observe,calib,out):
    recovery=out/'optical_reseat.json'
    reseat=None
    if recovery.exists():
        correction=json.loads(recovery.read_text())
        recovery.unlink()
        prior=[json.loads(line) for line in (out/'vision_control.jsonl').read_text().splitlines()]
        last=next(row for row in reversed(prior) if 'depth_m' in row)
        target=state().copy()
        target[7]-=max(.0004,last['depth_m']+.00170)
        move('Retract after contact',target,.80)
        reseat=np.array(correction['offset_yz_m'])
        with (out/'vision_control.jsonl').open('a') as f:
            f.write(json.dumps(dict(phase='retract_to_realign',previous_depth_m=last['depth_m'],offset_yz_m=reseat.tolist()))+'\n')
    if reseat is None and (out/'hold_reason.txt').is_file() and (out/'vision_control.jsonl').is_file():
        from continue_feed import final_feed
        rows=[json.loads(line) for line in (out/'vision_control.jsonl').read_text().splitlines()]
        if any(row['phase']=='feed' for row in rows):
            return final_feed(state,move,hold,observe,calib,out)
    def qnow():return state().copy()
    track=(out/'vision_control.jsonl').open('a',buffering=1)
    old_r=None
    def measure(search=.65,required_views=2):
        packets=[]
        for _ in range(4):
            hold('Optical sampling',1)
            packets.append(observe()[0])
        rgb={name:np.mean([im[name] for im in packets],axis=0).astype('uint8') for name in packets[0]}
        _,forces,g=observe()
        if not all(v['bilateral_contact'] for v in g.values()):raise RuntimeError('workpiece contact lost')
        q=qnow();cams={n:calib(n) for n in rgb}
        readings={}
        snap=out/f'register_{len(list(out.glob("register_*.json"))):03d}.json'
        snap.write_text(json.dumps(dict(frames=[n for n in rgb],calib={n:[t.tolist(),f] for n,(t,f) in cams.items()},q=q.tolist())))
        for side,kind,off in [('left','gold',-.00107),('right','sleeve',-.00055)]:
            t=tcp(q,side);guess=np.r_[t[:3,3]+np.array([off,0,0]),0.,0.]
            translation=wrist_translation(rgb,cams,kind,guess)
            result=None
            if translation is not None:
                center,errors=translation
                if max(errors)<2. and np.linalg.norm(center-guess[:3])<.0018:
                    result=(np.r_[center,0.,0.],errors)
            if result is None:result=recover(out,rgb,cams,kind,guess)
            readings[kind]=result[0]
            track.write(json.dumps(dict(phase='register',part=kind,estimate=result[0].tolist(),camera_residuals_px=result[1]))+'\n')
        pin,sl=readings['gold'],readings['sleeve']
        tip=pin[:3]+.0024915*np.r_[1,pin[3:]]/np.linalg.norm(np.r_[1,pin[3:]])
        mouth=sl[:3]-.0015*np.r_[1,sl[3:]]/np.linalg.norm(np.r_[1,sl[3:]])
        gap=mouth[0]-tip[0];offset=mouth[1:]-tip[1:]-(gap+.0007)*pin[3:]+.0007*sl[3:]
        return gap,offset,pin,sl
    gap,_,_,_=measure(.75,1)
    if not -.00025<gap<.025:raise RuntimeError('implausible observed separation')
    if gap>.002:
        t=qnow();t[7]+=gap-.00135;move('Approach observed gap',t,1.1)
    for k in range(10):
        gap,yz,pin,sl=measure(.70)
        if np.linalg.norm(yz)<.000035:break
        t=qnow();t[8]-=.60*np.clip(yz[0],-.00030,.00030);t[9]+=.60*np.clip(yz[1],-.00030,.00030)
        move('Visual centering',t,.19)
    else:raise RuntimeError('alignment residual too large')
    if reseat is not None:
        t=qnow()
        adjust=reseat-yz
        t[8]+=adjust[0]
        t[9]-=adjust[1]
        move('Optical correction',t,.24)
        gap,yz,pin,sl=measure(.70)
    reference_frame=sum(1 for _ in (out/'sensors.jsonl').open())-1
    hold('Force baseline',12)
    track.write(json.dumps(dict(phase='feed',reference_frame=reference_frame,gap_m=float(gap),depth_m=float(-gap),source='observed initial separation'))+'\n')
    track.close()
    from continue_feed import final_feed
    return final_feed(state,move,hold,observe,calib,out)
