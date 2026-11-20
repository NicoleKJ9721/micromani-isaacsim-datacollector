import numpy as np
from table_vision import project
class Notch:
 """Track the gold rear notch, viewed past the sleeve by the right wrist."""
 def __init__(self,image,T,f,g):
    self.t,self.f,self.g=T,f,g
    self.uv=project(g,T,f)
    self.p0=self.edge(image,0)
 def edge(self,image,hint):
    T,f,g=self.t,self.f,self.g
    uv=project(g+np.array([hint,0,0]),T,f)
    x,y=np.rint(uv).astype(int)
    patch=image[y-26:y+18,x-13:x+14].astype(float)
    c=np.minimum(patch[:,:,0],patch[:,:,1])-patch[:,:,2]
    # Fit the dark-to-gold edge. Isolated gold noise in a single pixel is ignored.
    on=(c>22)&(patch[:,:,1]>47)
    mask=on[:-1]&on[1:]
    valid=mask.any(axis=0)
    ys=np.argmax(mask,axis=0)
    valid &= (ys>0)&(ys<37)
    a=np.arange(len(ys))
    v0=c[np.maximum(ys-1,0),a];v1=c[ys,a]
    sy=ys-1+np.clip((22-v0)/np.maximum(v1-v0,.1),0,1)
    return np.array([a+x-13,sy+y-26]).T,valid
 def travel(self,im,h):
    p0,v0=self.p0
    ref3=self.g[0]
    T,f=self.t,self.f
    rays=(p0[:,0:1]-319.5)*T[0,:3]/f-(p0[:,1:2]-239.5)*T[1,:3]/f-T[2,:3]
    k=(ref3-T[3,0])/rays[:,0];world=T[3,:3]+k[:,None]*rays
    p1,v1=self.edge(im,h);good=v0&v1
    if good.sum()<15:return None
    for _ in range(3):
        proj=project(world+[h,0,0],T,f)[:,1]
        d=project(world+[h+.00005,0,0],T,f)[:,1]-proj
        delta=(p1[:,1]-proj)*.00005/d
        h+=np.median(delta[good])
    return h, np.median(abs(delta[good]-np.median(delta[good]))),good.sum()
