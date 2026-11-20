"""Recover an obscured registration from operator-selected pixels in two physical cameras."""
import json,time
import numpy as np
from PIL import Image
from table_vision import project

def triangulate(matches,cams):
    if len(matches)<2:raise ValueError('two optical views required')
    m=np.zeros((3,3));v=np.zeros(3);rays=[]
    for n,(u,w) in matches.items():
        T,f=cams[n];ray=T[0,:3]*(u-319.5)/f-T[1,:3]*(w-239.5)/f-T[2,:3]
        ray=ray/np.linalg.norm(ray);rays.append(ray)
        k=np.eye(3)-np.outer(ray,ray);m+=k;v+=k@T[3,:3]
    if np.linalg.cond(m)>150:raise ValueError('poor stereo baseline')
    pt=np.linalg.solve(m,v)
    err=max(np.linalg.norm(project(pt,*cams[n])-uv) for n,uv in matches.items())
    if err>2.5:raise ValueError('pixel disagreement exceeds 2.5 px')
    return pt,float(err)

def recover(out,images,cams,kind,guess):
    path=out/f'review_{kind}_{time.time_ns()}';path.mkdir()
    for n,im in images.items():Image.fromarray(im).save(path/(n+'.png'))
    (path/'calibration.json').write_text(json.dumps({n:[t.tolist(),f] for n,(t,f) in cams.items()}))
    (path/'roi.json').write_text(json.dumps(guess.tolist()))
    print('REVIEW',path,kind,flush=True)
    for _ in range(900):
        response=path/'pixels.json'
        if response.is_file():
            d=json.loads(response.read_text())
            if d.get('stop'):raise RuntimeError('operator stopped on insufficient visible evidence')
            a,e=triangulate(d['rear']['pixels'],cams);b,h=triangulate(d['front']['pixels'],cams)
            xa=float(d['rear']['cad_x_m']);xb=float(d['front']['cad_x_m'])
            if not .00046<xb-xa<.0031:raise ValueError('invalid CAD features')
            direction=(b-a)/np.linalg.norm(b-a)
            if direction[0]<.95 or abs(np.linalg.norm(b-a)-(xb-xa))>.00020:raise ValueError('inconsistent rim spacing')
            return np.r_[a-xa*direction,direction[1:]/direction[0]],[e,h]
        time.sleep(2)
    raise RuntimeError('no valid optical annotation')
