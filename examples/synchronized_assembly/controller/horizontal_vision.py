"""Register visible CAD rim edges to calibrated RGB frames, with occlusion rejection."""
import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.ndimage import map_coordinates
from table_vision import project

def rim_model(kind):
    # x increases toward the stationary right side of the cell in each model.
    sections=[(-.000008,.00135),(.00049,.00135),(.00249,.00127)] if kind=='gold' else [
        (-.0015,.0016),(-.0015,.00136),(-.0009,.002),(0.,.0045),(.0005,.0045),
        (.0005,.0025),(.0015,.0024),(.0015,.00136)]
    ang=np.linspace(0,2*np.pi,56,endpoint=False)
    return np.array([np.stack([np.full_like(ang,x),r*np.cos(ang),r*np.sin(ang)],axis=1) for x,r in sections])

def world_rims(model,x):
    # x is in mm, angular parameters are slopes of the cylinder centreline.
    axis=np.r_[1.,x[3:]];axis/=np.linalg.norm(axis)
    y=np.array([-axis[1],axis[0],0.]);y/=np.linalg.norm(y)
    z=np.cross(axis,y)
    return model@np.stack([axis,y,z])+x[:3]*.001

def fields(images,kind):
    out={}
    for n,im in images.items():
        if kind=='gold':
            v=im.astype(np.float32);chrom=np.minimum(v[:,:,0],v[:,:,1])-v[:,:,2]
            m=np.uint8(chrom>13)*255
            e=cv2.Canny(m,25,65)
            e|=np.where((chrom>9)&(cv2.Canny(cv2.cvtColor(im,cv2.COLOR_RGB2GRAY),8,24)>0),255,0).astype('uint8')
        else:
            e=cv2.Canny(cv2.cvtColor(im,cv2.COLOR_RGB2GRAY),38,95)
        out[n]=cv2.distanceTransform(np.uint8(e==0),cv2.DIST_L2,5)
    return out

def register(images,cameras,kind,initial,search_mm=.70,required_views=2):
    model=rim_model(kind);dt=fields(images,kind);names=list(images)
    x0=np.array(initial,float).copy();x0[:3]*=1000.
    def cost(x,detail=False):
        rings=world_rims(model,x);scores=[]
        for name in names:
            T,f=cameras[name];uv=project(rings,T,f);coords=np.stack([uv[:,:,1],uv[:,:,0]])
            d=map_coordinates(dt[name],coords,order=1,mode='constant',cval=15.)
            # Permit portions of each rim to be hidden. Two views must still
            # corroborate the visible geometry.
            best=np.sort(np.minimum(d,8.),axis=1)[:,:32].mean(axis=1)
            scores.append(float(np.sort(best)[:max(2,len(best)//2)].mean()))
        if detail:return scores
        return np.mean(np.sort(scores)[:required_views])+.07*np.mean(scores)
    bounds=list(zip(x0[:3]-search_mm,x0[:3]+search_mm))+[(-.10,.10)]*2
    res=minimize(cost,x0,method='Powell',bounds=bounds,options={'maxiter':9,'xtol':.003,'ftol':.0005})
    scores=cost(res.x,True);x=res.x.copy()
    if np.sort(scores)[required_views-1]>2.5 or np.any(abs(x[:3]-x0[:3])>.98*search_mm):return None
    x[:3]*=.001
    return x,scores
