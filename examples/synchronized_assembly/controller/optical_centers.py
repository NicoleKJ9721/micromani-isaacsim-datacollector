"""Locate the leading gold silhouette and the outside of the sleeve flange in the wrist pair."""
import cv2,numpy as np
from table_vision import project

def projected_support(cams,rings,dirs):
    uv=project(rings,*cams);i=(uv@dirs.T).argmax(axis=0)
    return uv[i]

def wrist_translation(images,cams,kind,initial):
    guess=np.asarray(initial)[:3].copy()
    angles=np.linspace(0,2*np.pi,240,endpoint=False)
    if kind=='gold':sections=[(.002392,.00135),(.002492,.00125)]
    else:sections=[(0,.00450),(.00050,.00450)]
    ring=np.concatenate([np.column_stack((angles*0+x,r*np.cos(angles),r*np.sin(angles))) for x,r in sections])
    obs=[]
    for n in ('left_wrist','right_wrist'):
        camera=cams[n];im=images[n]
        center=project(guess,camera[0],camera[1]);ax=project(guess+[.001,0,0],*camera)-center;ax=ax/np.linalg.norm(ax)
        lateral=np.array([-ax[1],ax[0]])
        if kind=='gold':
            th=np.deg2rad(np.arange(-65,66,13));dirs=np.cos(th)[:,None]*ax+np.sin(th)[:,None]*lateral
            ch=np.minimum(im[:,:,0],im[:,:,1]).astype(float)-im[:,:,2]
            mask=np.uint8(ch>16)
            num,lab,st,cent=cv2.connectedComponentsWithStats(mask)
            target=project(guess+[.0016,0,0],*camera)
            choices=[j for j in range(1,num) if st[j,4]>22 and np.linalg.norm(cent[j]-target)<65]
            if not choices:return None
            tag=min(choices,key=lambda j:np.linalg.norm(cent[j]-target))
            yy,xx=np.nonzero(lab==tag);pix=np.column_stack((xx,yy))
            # Extreme support of the visible tip faces the sleeve in each image.
            supports=pix@dirs.T
            vals=np.sort(supports,axis=0)[-3:].mean(axis=0)+.45
        else:
            # Outside silhouette of the wide flange. Both lateral overhangs are
            # clear of the cylindrical boss and grasping tips.
            th=np.deg2rad(np.r_[np.arange(-62,63,6),np.arange(118,243,6)])
            dirs=np.cos(th)[:,None]*lateral+np.sin(th)[:,None]*ax
            pred=projected_support(camera,ring+guess,dirs)
            gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY).astype('float32')
            gx=cv2.Sobel(gray,-1,1,0,ksize=3);gy=cv2.Sobel(gray,-1,0,1,ksize=3)
            # Score a coherent translated outline, rejecting isolated rim reflections.
            shift=np.arange(-15,16,.5);delta=np.stack(np.meshgrid(shift,shift),axis=-1).reshape(-1,2)
            pts=pred[None,:,:]+delta[:,None,:]
            ux=pts[:,:,0].astype('float32');vy=pts[:,:,1].astype('float32')
            vx=cv2.remap(gx,ux,vy,cv2.INTER_LINEAR);v_y=cv2.remap(gy,ux,vy,cv2.INTER_LINEAR)
            norm=np.hypot(vx,v_y)
            weight=np.minimum(norm/210,1)*abs(vx*dirs[:,0]+v_y*dirs[:,1])/(norm+1)
            score=weight.mean(axis=1)
            winner=int(score.argmax())
            if score[winner]<.25:return None
            grid=score.reshape(len(shift),len(shift));iy,ix=np.unravel_index(winner,grid.shape)
            if min(iy,ix,len(shift)-1-iy,len(shift)-1-ix)<1:return None
            def fine(lo,mid,hi):
                denom=lo-2*mid+hi
                return np.clip(.25*(lo-hi)/denom,-.45,.45) if denom< -1e-7 else 0.
            adjust=np.array([fine(grid[iy,ix-1],grid[iy,ix],grid[iy,ix+1]),fine(grid[iy-1,ix],grid[iy,ix],grid[iy+1,ix])])
            vals=np.sum((pred+delta[winner]+adjust)*dirs,axis=1)
        obs.append((camera,dirs,vals))
    def residual(x):
        return np.concatenate([np.sum(projected_support(c,ring+x,d)*d,axis=1)-val for c,d,val in obs])
    x=guess.copy()
    for _ in range(12):
        err=residual(x);jac=np.stack([(residual(x+step)-err)/.000001 for step in np.eye(3)*.000001],axis=1)
        w=np.minimum(1,1.5/np.maximum(.0001,abs(err)))
        dx=np.linalg.lstsq(jac*w[:,None],-err*w,rcond=1e-7)[0]
        x+=np.clip(dx,-.00045,.00045)
        if np.linalg.norm(dx)<1e-7:break
    errs=[float(np.sqrt(np.mean((np.sum(projected_support(c,ring+x,d)*d,axis=1)-val)**2))) for c,d,val in obs]
    return x,errs
