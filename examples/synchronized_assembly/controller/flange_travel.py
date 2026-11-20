"""Measure relative axial flange motion by reprojecting its visible annulus between native RGB views."""
import cv2
import numpy as np
from table_vision import project

class FlangeTravel:
    def __init__(self,im,T,f,center):
        self.T,self.f=T,f
        def gray(im):return cv2.cvtColor(im,cv2.COLOR_RGB2GRAY).astype('float32')
        self.gray=gray
        v=gray(im);o=np.array(center);x=o[0]+.00025
        pts=np.argwhere(np.ones_like(v,dtype=bool));uv=pts[:,::-1]
        rays=(uv[:,0:1]-319.5)*T[0,:3]/f-(uv[:,1:2]-239.5)*T[1,:3]/f-T[2,:3]
        k=(x-T[3,0])/rays[:,0];world=T[3,:3]+k[:,None]*rays
        dist=np.linalg.norm(world[:,1:]-o[1:],axis=1)
        mask=(k>0)&(dist>.00315)&(dist<.00495)
        pts=pts[mask];world=world[mask]
        gx=cv2.Sobel(v,-1,1,0,ksize=3);gy=cv2.Sobel(v,-1,0,1,ksize=3)
        # Distinct flange side edges dominate axial translation. Discard low texture.
        ds=project(world-[.0001,0,0],T,f)-pts[:,::-1]
        grad=np.stack([gx[pts[:,0],pts[:,1]],gy[pts[:,0],pts[:,1]]],axis=1)
        strength=abs((grad*ds).sum(axis=1))/np.maximum(.01,np.linalg.norm(ds,axis=1))
        good=(strength>25)&(v[pts[:,0],pts[:,1]]>30)
        self.world=world[good][::max(1,good.sum()//400)]
        pix=pts[good][::max(1,good.sum()//400)]
        self.ref=v[pix[:,0],pix[:,1]]
        if len(self.ref)<12:raise ValueError('not enough flange gradients')
    def travel(self,im,hint=.0014,span=.00165,min_travel=-.00015):
        v=self.gray(im)
        dist=np.arange(max(min_travel,hint-span),hint+span+.000005,.00001)
        uv=project(self.world[None,:,:]-dist[:,None,None]*np.array([1.,0,0]),self.T,self.f)
        vals=cv2.remap(v,uv[:,:,0].astype('float32'),uv[:,:,1].astype('float32'),cv2.INTER_LINEAR)
        diff=np.abs(vals-self.ref)
        score=np.mean(np.minimum(diff,42),axis=1)
        j=score.argmin()
        if j in (0,len(score)-1):return None
        rat=np.min(np.where(abs(dist-dist[j])>.00016,score,np.inf))-score[j]
        return float(dist[j]),float(score[j]),float(rat),len(self.ref)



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
