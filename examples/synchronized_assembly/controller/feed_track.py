"""Estimate axial travel from sleeve rim features in a stationary physical camera."""
import cv2
import numpy as np
from table_vision import project
class RimTravel:
    def __init__(self,im,T,f,origin,kind="sleeve"):
        self.T,self.f=T,f;self.o=np.array(origin)
        self.gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY)
        center=project(self.o,T,f)
        mask=np.zeros(im.shape[:2],np.uint8)
        if kind=='sleeve':
            angle=np.linspace(0,2*np.pi,100)
            hull=project(self.o+np.stack([angle*0,.0045*np.cos(angle),.0045*np.sin(angle)],axis=1),T,f)
            cv2.fillConvexPoly(mask,np.int32(np.round(center+1.08*(hull-center))),255)
            cv2.fillConvexPoly(mask,np.int32(np.round(center+.48*(hull-center))),0)
            spread=im.max(axis=2).astype(float)-im.min(axis=2)
            metal=cv2.dilate(np.uint8((self.gray>75)&(spread<45))*255,np.ones((5,5),np.uint8))
        else:
            length=np.linalg.norm(project(self.o+[0,.001,0],T,f)-center)
            cv2.circle(mask,tuple(np.rint(center).astype(int)),int(2.4*length),255,-1)
            chrom=np.minimum(im[:,:,0],im[:,:,1]).astype(float)-im[:,:,2]
            metal=cv2.dilate(np.uint8(chrom>13)*255,np.ones((5,5),np.uint8))
        mask=cv2.bitwise_and(mask,metal)
        self.uv=cv2.goodFeaturesToTrack(self.gray,120,.012,3,mask=mask)
        if self.uv is None or len(self.uv)<6:raise ValueError('too few visible '+kind+' features')
        self.du=(project(self.o+[.0001,0,0],T,f)-center)/.0001
    def travel(self,im):
        gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY)
        uv,ok,_=cv2.calcOpticalFlowPyrLK(self.gray,gray,self.uv,None,winSize=(21,21),maxLevel=3)
        orig,back,_=cv2.calcOpticalFlowPyrLK(gray,self.gray,uv,None,winSize=(21,21),maxLevel=3)
        m=ok.ravel().astype(bool)&back.ravel().astype(bool)&(np.linalg.norm(orig[:,0]-self.uv[:,0],axis=1)<.9)
        flow=uv[m,0]-self.uv[m,0]
        if len(flow)<6:return None
        axial=flow@self.du/(self.du@self.du)
        cross=np.linalg.norm(flow-axial[:,None]*self.du,axis=1)
        axial=axial[cross<2.8]
        if len(axial)<6:return None
        middle=np.median(axial);stable=abs(axial-middle)<.00008
        if stable.sum()<6:return None
        return float(-np.median(axial[stable])),int(stable.sum())
