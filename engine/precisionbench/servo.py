"""AC-One public command conventions. Inverse kinematics on a private data buffer.
All translation targets are in metres in the base_link frame, all rotations in radians or xyzw.
"""
import hashlib,json
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
from .ethernet import bound,aspose
from .adapters import System

TCP_AXES=np.array([[0.,0.,-1.],[0.,-1.,0.],[-1.,0.,0.]]).T@np.diag([1.,-1.,-1.])
def pack(q,gap):return np.r_[q,.5*gap,.5*gap]
def public(u):
    if u.shape!=(8,)or u[6]!=u[7]:raise ValueError('asymmetric inputs')
    return np.r_[u[:6],u[6]+u[7]]

class Servo:
 def __init__(self,x,protocol):
    self.model=m=x.m;self.p=p=protocol
    self.off=j=x.a
    self.arm=slice(j,j+6);self.jaw=slice(j+6,j+8);self.full=slice(j,j+8)
    self.tip=t=m.site(x.tip).id
    self.mount=m.site_bodyid[t].item()
    self.local=m.site_pos[t]
    assert np.array_equal(m.site_quat[t],[1.,0.,0.,0.])
    self.base=m.body('base_link').pos.copy()
    assert np.array_equal(m.body('base_link').quat,[1.,0.,0.,0.])
    assert np.all(m.actuator_trnid[self.full,0]==np.arange(j,j+8))
    assert np.all(m.jnt_qposadr[self.full]==np.arange(j,j+8))
    self.k=mj.MjData(m);self.k.qpos[:]=x.d.qpos
    self.jac=np.empty((6,m.nv),float)
    self.low,self.high=m.actuator_ctrlrange[self.arm].T
    upper=2.*m.actuator_ctrlrange[self.jaw,1].min()
    if p.command in ('delta_base','delta_tool'):
        lo=np.r_[[-.015]*3,[-.14]*3,0.];hi=np.r_[[.015]*3,[.14]*3,upper]
    elif p.command=='pose_base':
        lo=np.r_[[-1.4]*3,[-1.]*4,0.];hi=np.r_[[1.4]*3,[1.]*4,upper]
    elif p.command=='joint':lo=np.r_[self.low,0.];hi=np.r_[self.high,upper]
    else:raise ValueError('No privileged shortcut in the AC-One servo.')
    self.action_space=bound(lo,hi)
    self.period=round(1./(p.hz*m.opt.timestep))
    if abs(self.period*m.opt.timestep*p.hz-1.)>1.e-9:raise ValueError('not on the integration grid')
    self.slices=max(1,round(200./p.hz))
 def forward(self,q):
    m=self.model;b=self.mount;d=self.k;d.qpos[self.arm]=q
    mj.mj_kinematics(m,d)
    r=d.xmat[b].reshape(3,3)
    return d.xpos[b]+r@self.local-self.base,r@TCP_AXES
 def solve(self,xyz,R,q):
    m=self.model;d=self.k
    for _ in range(40):
        p,T=self.forward(q)
        v=Rot.from_matrix(R@T.T).as_rotvec()
        g=np.r_[xyz-p,v*.15]
        if np.max(abs(g))<2.e-9:return q
        mj.mj_comPos(m,d)
        mj.mj_jac(m,d,self.jac[:3],self.jac[3:],p+self.base,self.mount)
        J=self.jac[:,self.arm].copy();J[3:]*=.15
        delta=np.linalg.solve(J.T@J+np.eye(6)*1.e-9,J.T@g)
        q=np.clip(q+delta/max(1.,abs(delta).max()/.15),self.low,self.high)
    raise ArithmeticError('unreachable target')
 def plan(self,ctrl,u):
    """Plan all interpolation points before changing live d.ctrl. A failed solve has no dynamics side effects."""
    if not self.action_space.contains(u) or not np.isfinite(u).all():raise ValueError('action bounds')
    p=self.p;q0=ctrl[self.arm].copy();g0=ctrl[self.jaw].sum()
    q=q0;cmds=[];k=self.slices
    if p.command!='joint':
        x0,r0=self.forward(q0)
        if p.command=='pose_base':
            if abs(np.linalg.norm(u[3:7])-1.)>1.e-5:raise ValueError('non-unit xyzw')
            v=u[:3]-x0;w=Rot.from_matrix(Rot.from_quat(u[3:7]).as_matrix()@r0.T).as_rotvec()
        else:
            axes=r0 if p.command=='delta_tool'else np.eye(3)
            v=axes@u[:3];w=axes@u[3:6]
    for n in range(1,k+1):
        t=n/k
        if p.command=='joint':
            q=u[:-1]if n==k else q0+t*(u[:-1]-q0)
        else:q=self.solve(x0+v*t,Rot.from_rotvec(w*t).as_matrix()@r0,q)
        g=u[-1]if n==k else g0+t*(u[-1]-g0)
        cmds.append((pack(q,g),round(self.period*t)-round(self.period*(n-1)/k)))
    return cmds
 def sense(self,d):
    q=d.qpos[self.arm]
    return dict(q=q,dq=d.qvel[self.arm],tcp=aspose(*self.forward(q)),
                gripper=np.array([d.qpos[self.jaw].sum()]),target_q=d.ctrl[self.arm],
                target_gripper=np.array([d.ctrl[self.jaw].sum()]))
 def contract(self,wrist,task,tool):
    from usbbay.bimanual import cams
    m=self.model;p=self.p
    names=tuple(m.joint(i).name for i in range(self.off,self.off+8))
    sensors={}
    for name in p.cameras:
        i=m.camera(name).id;link=m.body(m.cam_bodyid[i].item()).name
        if link!=cams[name]['parent']:raise ValueError('camera parent')
        sensors[name]=dict(extrinsic=[link,m.cam_pos[i].tolist(),m.cam_quat[i].tolist()],K=cams[name]['K'])
    # A model trained with a different gripper, side or camera registration is not drop-in.
    data=dict(joints=names,tool=tool,axis=m.jnt_axis[self.full].tolist(),limits=m.jnt_range[self.full].tolist(),
        base=self.base.tolist(),mount=m.body(self.mount).name,tcp=self.local.tolist(),axes=TCP_AXES.tolist(),
        camera_order=list(p.cameras),width=p.width,servo=m.actuator_gainprm[self.full,0].tolist(),
        interval=p.stride,sensors=sensors,rate=p.hz,command=p.command)
    sha=hashlib.sha256(json.dumps(data,sort_keys=True).encode()).hexdigest()
    units={'delta_base':'m/rad/m','delta_tool':'m/rad/m','joint':'rad/m','pose_base':'m/xyzw/m'}[p.command]
    return System('ac',p.command,p.hz,names,wrist,sha,calibration_type='ac-dual-v1',units=units,task=task)
