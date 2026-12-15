"""Right-arm, upright Cartesian control. No target poses are read by the servo."""
import numpy as np
from math import sqrt, acos, hypot, atan2, pi, sin, cos
import mujoco as mj
from .scene import v
from .scene import yaw
START=v(.366,-.075,.119,0.,.037)
# command displacement bounds in metres / radians per 40 ms
DELTA=v(.006,.006,.006,.115,.006)
LOW=v(.153,-.204,.006,-1.17,.0009)
HIGH=v(.435,.146,.139,1.43,.072)
PERIOD=.04
SAMPLE=.005
def ik(x,y,z,theta,gap):
    dx=x+.01602+.001786*sin(theta);dy=y+.25-.001786*cos(theta)
    psi=atan2(dy,dx)
    r=hypot(dx,dy)-.02
    h=z-(.085+.0215+.040)+.06775+.02895+.15297
    a,b=.264,hypot(.245,.056)
    c=(r*r+h*h-a*a-b*b)/(2*a*b)
    if abs(c)>1.:raise ValueError("outside reach")
    shoulder=pi-atan2(h,r)-atan2(b*sqrt(max(0.,1.-c*c)),a+b*c)
    elbow=pi-atan2(.056,.245)-acos(c)
    return np.array([psi,shoulder,elbow,shoulder-elbow-pi/2,0.,psi-theta,gap/2,gap/2])
class Servo:
    def __init__(self,m,d):
        self.m=m;self.d=d;self.target=START.copy()
        self.lo,self.hi=m.actuator_ctrlrange.T
        assert np.array_equal(m.jnt_qposadr[m.actuator_trnid[:,0]],np.arange(8))
        self.site=m.site("right_tcp").id
        self.ticks=round(SAMPLE/m.opt.timestep)
        assert self.ticks>0 and abs(self.ticks*m.opt.timestep-SAMPLE)<1e-12
        self.sub=round(PERIOD/SAMPLE)
        self.blocked=0
        self.fine=any(m.body(i).name=='puck' for i in range(m.nbody))
        q=ik(*self.target)
        d.qpos[:8]=q;d.ctrl[:]=q
        mj.mj_forward(m,d)
        mj.mj_step(m,d,nstep=round(.16/m.opt.timestep))
        mj.mj_forward(m,d)
    def read(self):
        d=self.d
        u=d.site_xmat[self.site].reshape(3,3)
        a=atan2(-u[0,1],u[1,1])
        return np.r_[d.site_xpos[self.site],a,d.qpos[6]+d.qpos[7]]
    def act(self,action,judge=None):
        m,d=self.m,self.d
        a=np.asarray(action,dtype=float)
        if a.shape!=(5,) or not np.isfinite(a).all() or np.max(np.abs(a))>1.000001:
            raise ValueError("action must be 5 finite floats in [-1,1]")
        aim=np.clip(self.target+DELTA*a,LOW,HIGH)
        inc=(aim-self.target)/self.sub
        if np.max(abs(inc))<1e-14:inc=None
        for j in range(self.sub):
            if inc is not None:
                u=self.target+inc
                try:
                    q=ik(*u)
                    if np.any(q<self.lo) or np.any(q>self.hi):raise ValueError
                except ValueError:
                    self.blocked+=1
                    inc=None
                else:
                    self.target=u
                    if self.fine:
                        dq=(q-d.ctrl)/self.ticks
                        for _ in range(self.ticks-1):
                            d.ctrl[:]+=dq
                            mj.mj_step(m,d)
                            if judge is not None:judge.check_skid(d)
                    d.ctrl[:]=q
            if self.fine:
                for _ in range(1 if inc is not None else self.ticks):
                    mj.mj_step(m,d)
                    if judge is not None:judge.check_skid(d)
            else:mj.mj_step(m,d,nstep=self.ticks)
            if judge is not None:judge.observe(d)
        # mj_step stores pose fields from the beginning of the last substep.
        mj.mj_fwdPosition(m,d)
