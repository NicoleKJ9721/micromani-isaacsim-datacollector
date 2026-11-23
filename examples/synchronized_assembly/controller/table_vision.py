"""Detect visible metal parts and back-project their image centres to calibrated planes."""
import cv2
import numpy as np
def ray_plane(uv,T,f,z):
    u,v=uv
    ray=((u-319.5)/f*T[0,:3]-(v-239.5)/f*T[1,:3]-T[2,:3])
    if abs(ray[2])<1e-6:return None
    k=(z-T[3,2])/ray[2]
    return T[3,:3]+k*ray if k>0 else None

def tabletop(rgb,T,f,table_z=.1984,table_y=-.09):
    hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
    gray=cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    out={'gold':[],'sleeve':[]}
    for kind in out:
        mask=(cv2.inRange(hsv,np.array([9,38,18]),np.array([46,255,255])) if kind=='gold' else cv2.inRange(gray,150,255))
        if kind=='gold':
            # A shaded rim can split into several small gold reflections in raw RTX RGB.
            # Join only nearby chromatic pixels and use their centroid, not the dark surround.
            evidence=cv2.inRange(hsv,np.array([7,28,10]),np.array([50,255,255]))
            chrom=np.minimum(rgb[:,:,0],rgb[:,:,1]).astype(float)-rgb[:,:,2]
            evidence[chrom<3]=0
            mask=cv2.morphologyEx(evidence,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
            mask=cv2.dilate(mask,np.ones((3,3),np.uint8))
        ctr,hier=cv2.findContours(mask,cv2.RETR_TREE,cv2.CHAIN_APPROX_SIMPLE)
        for j,curve in enumerate(ctr):
            if hier[0,j,3]!=-1 and kind=='gold':continue
            a=cv2.contourArea(curve)
            if a<6:continue
            x,y,w,h=cv2.boundingRect(curve)
            if not (.4<h/w<2.6 and 3<=w<=100):continue
            if kind=='sleeve' and hier[0,j,2]<0:continue
            m=cv2.moments(curve)
            if not m['m00']:continue
            uv=np.array([m['m10']/m['m00'],m['m01']/m['m00']])
            if kind=='gold':
                yy,xx=np.nonzero(evidence[y:y+h,x:x+w])
                if len(xx)<4:continue
                weights=np.maximum(1,chrom[y+yy,x+xx])
                uv=np.array([x+np.average(xx,weights=weights),y+np.average(yy,weights=weights)])
            # Sleeve outer contour is its flange; the gold upper rim is at its top.
            z=table_z+(.0020 if kind=='sleeve' else .0014)
            xyz=ray_plane(uv,T,f,z)
            if xyz is None or abs(xyz[0])>(.050-(.0045 if kind=='sleeve' else .00135)) or abs(xyz[1]-table_y)>.03:continue
            range_cam=np.dot(T[3,:3]-xyz,T[2,:3])
            size=f*(.009 if kind=='sleeve' else .0027)/range_cam
            if kind=='gold' and not .4*size<max(w,h)<1.95*size+2:continue
            if kind=='sleeve' and not .60*size<max(w,h)<1.50*size:continue
            out[kind].append((uv,xyz))
    return out

def wlt_pocket_candidates(detections):
    """Keep RGB observations in the fixed J2 and T storage zones of the WLT tray."""
    bounds = {'gold': (-.0445, -.0305, -.093, -.074),
              'sleeve': (-.018, .018, -.122, -.108)}
    result = {}
    for kind, (xmin, xmax, ymin, ymax) in bounds.items():
        result[kind] = [row for row in detections[kind]
                        if xmin <= row[1][0] <= xmax and ymin <= row[1][1] <= ymax]
    return result

def project(points,T,f):
    cam=(np.asarray(points)-T[3,:3])@T[:3,:3].T
    return np.array([319.5,239.5])+f*cam[...,:2]*np.array([-1,1])/cam[...,2:3]

def fit_wrist_rim(im,T,f,xy,kind):
    """Match the projected rim to natural colour/brightness edges of the visible part."""
    if kind=='gold':
        v=im.astype(np.float32)
        colour=np.minimum(v[:,:,0],v[:,:,1])-v[:,:,2]
        edges=colour>15
        rings=[(.00135,.2009),(.00135,.2004)]
    else:
        gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY)
        edges=cv2.Canny(gray,28,75)>0
        rings=[(.0045,.2004),(.00136,.2014)]
    dt=cv2.distanceTransform(np.uint8(~edges),cv2.DIST_L2,3)
    angles=np.arange(0,2*np.pi,2*np.pi/72)
    origin=np.asarray(xy)
    best=None
    for span,dx in ((.0023,.00009),(.00013,.00002)):
        around=origin if best is None else best[1]
        rg=np.arange(-span,span+dx*.2,dx)
        offsets=np.stack(np.meshgrid(rg,rg),axis=-1).reshape(-1,2)
        centers=around+offsets
        total=np.zeros(len(centers));coverage=np.zeros(len(centers))
        for radius,z in rings:
            ring=np.stack((np.cos(angles)*radius,np.sin(angles)*radius),axis=-1)
            xyz=np.empty((len(centers),len(angles),3))
            xyz[:,:,:2]=centers[:,None,:]+ring;xyz[:,:,2]=z
            uv=np.rint(project(xyz,T,f)).astype(int)
            ok=(uv[:,:,0]>=0)&(uv[:,:,0]<640)&(uv[:,:,1]>=0)&(uv[:,:,1]<480)
            d=dt[np.clip(uv[:,:,1],0,479),np.clip(uv[:,:,0],0,639)]
            d=np.where(ok,d,24.)
            total+=np.mean(np.minimum(d,7),axis=1);coverage+=np.mean(d<2.5,axis=1)
        j=np.argmin(total)
        best=(float(total[j]/len(rings)),centers[j],float(coverage[j]/len(rings)))
    return best if best[2]>.38 else None
