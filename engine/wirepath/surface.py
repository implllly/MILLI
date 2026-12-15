"""Continuous outer surface of the actual capsule union, in mm. Outer bends are spherical. Inside joins meet at a miter."""
import numpy as np
COUNT=64
EDGES=5
def unit(v):return v/np.maximum(1.e-14,np.linalg.norm(v,axis=-1,keepdims=True))
def sweep(frames,h,r,width=COUNT,steps=EDGES):
    p=frames[:,:3,3];x=frames[:,:3,0];y=frames[:,:3,1]
    dot=lambda a,b:np.sum(a*b,axis=-1,keepdims=True)
    start=np.r_[x[:1],x];end=np.r_[x,x[-1:]]
    t=unit(start+end);s=unit(end-start)
    # Zero curvature sections still need a defined perpendicular basis.
    b=unit(np.cross(t,s));f=np.r_[y[:1],y]+np.r_[y,y[-1:]]
    f=unit(f-t*dot(t,f));q=np.cross(t,f)
    z=np.linalg.norm(end-start,axis=-1)*.5
    mask=z<1.e-6;s[mask]=f[mask];b[mask]=q[mask]
    half=np.arcsin(np.clip(z,0.,.999999999));phase=np.arctan2(dot(f,b),dot(f,s)).ravel()
    angle=2.*np.pi*np.arange(width)/width
    radii=np.cos(phase[:,None]+angle)
    plane=np.sin(phase[:,None]+angle)
    beta=half[:,None]*np.linspace(-1.,1.,steps)
    cs=np.cos(beta)[:,:,None];sn=np.sin(beta)[:,:,None]
    u=radii[:,None,:]
    yn=np.where(u>0.,u/np.cos(half)[:,None,None],u*cs)
    xt=np.where(u>0.,0.,-u*sn)
    endpoints=np.r_[p,p[-1:]+h*x[-1:]]
    xyz=endpoints[:,None,None,:]+r*(yn[:,:,:,None]*s[:,None,None,:]+xt[:,:,:,None]*t[:,None,None,:]+
            plane[:,None,:,None]*b[:,None,None,:])
    return xyz.reshape(-1,width,3)[steps-1:-(steps-1)]
def trial(name):
    from .cell import Plate,Rig,OUT
    import json,mujoco as mj
    with np.load(OUT/'pilots'/(name+'.npz'))as v:
        c=Plate(**json.loads(v['cfg'].item()));x=Rig(c);d=x.d;m=x.m;b=m.body('span0').id
        indices=[0,1203,2021,2863,4155,5280,-1]
        for j in indices:
            d.qpos[:]=v['q'][j];mj.mj_forward(m,d)
            f=np.zeros((c.n,4,4));f[:,:3,:3]=d.xmat[b:b+c.n].reshape(-1,3,3);f[:,:3,3]=d.xpos[b:b+c.n]*1000.
            vtx=sweep(f,c.h,c.r)
            p=vtx.reshape(-1,3);f0=f[:,:3,3];t=f[:,:3,0]
            def dist(p):
                r=p[:,None,:]-f0[None]
                u=(r*t[None]).sum(-1).clip(0.,c.h)
                return np.linalg.norm(r-t[None]*u[:,:,None],axis=-1).min(-1)-c.r
            test=dist(p);mid=(vtx[1:]+vtx[:-1]+np.roll(vtx[1:],1,1)+np.roll(vtx[:-1],1,1))*.25
            z=dist(mid.reshape(-1,3));print(j,vtx.shape,'vertices_um',np.abs(test).max()*1000.,'centres_um',abs(z).max()*1000.,flush=True)
if __name__=='__main__':trial('A01')
