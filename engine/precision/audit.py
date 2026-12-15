"""Strict independent acceptance checks at simulator rate (blind to the reward).
Stats computed before integration by mj_step, therefore force and geometry agree.
"""
import mujoco as mj
import numpy as np
from .cell import Cell, LENGTH, HEAD
from .env import Insertion

class AuditCell(Cell):
    entry=.0002
    def reset_audit(self):
        self.audit=dict(max_overlap=0.,peak_contact=0.,peak_speed=0.,held_ticks=0,
                        wall_contact_ticks=0,unphysical=False,solver_warning=False,
                        crossing_count=0,entered=False,bilateral_ticks=0,max_tilt=0.,
                        tested_steps=0,retained_ticks=0)
        self.previous=None
        self.force=np.zeros(6)
        self.walls=set(range(self.m.geom('wall0').id,self.m.geom('support').id+1))
        self.capands=self.shafts|{self.capid}
        if hasattr(self,'socket_ids'):
            self.capands=self.capands|self.socket_ids
            self.walls=set(np.flatnonzero(self.m.geom_bodyid==self.hid))
        self.finger_names=getattr(self.arm,'finger_names',('right_link17','right_link18'))
        self.fingers=set(np.where(np.isin(self.m.geom_bodyid,[self.m.body(n).id for n in self.finger_names]))[0])
    def init(self,*args,**kwargs):
        self.reset_audit()
        super().init(*args,**kwargs)
    def measure(self):
        d,m,a=self.d,self.m,self.audit
        h,tip,axis=self.pose()
        depth=self.target[2]-tip[2]
        x,y=tip[:2]-self.target[:2]
        lateral2=x*x+y*y
        a['tested_steps']+=1
        if self.previous is not None:
            delta=tip-self.previous
            v=float(np.sqrt(delta@delta)/m.opt.timestep)
            a['peak_speed']=max(a['peak_speed'],v)
            if v>1.0:a['unphysical']=True
            if depth>=self.entry and self.previous[2]>self.target[2]-self.entry:
                a['crossing_count']+=1
                if lateral2<=(self.clearance+.00010)**2:a['entered']=True
                else:a['unphysical']=True
        self.previous=tip
        seen=0; wall=False; supported=False
        ids=d.contact.geom
        dist=d.contact.dist
        if len(dist):
            overlap=-float(dist.min())
            a['max_overlap']=max(a['max_overlap'],overlap)
            for k,(g0,g1) in enumerate(ids):
                if g0 not in self.capands and g1 not in self.capands:continue
                if g0 in self.fingers or g1 in self.fingers:
                    seen|=1 if self.m.body(self.finger_names[0]).id in (m.geom_bodyid[g0],m.geom_bodyid[g1]) else 2
                elif g0 in self.walls or g1 in self.walls:
                    wall=True
                    if self.capid in (g0,g1): supported=True
                    mj.mj_contactForce(m,d,k,self.force)
                    a['peak_contact']=max(a['peak_contact'],abs(float(self.force[0])))
        a['wall_contact_ticks']+=int(wall)
        a['bilateral_ticks']+=int(seen==3)
        a['max_tilt']=max(a['max_tilt'],1.-float(axis[2]))
        settled=(axis[2]>0.9996573249755573 and abs(depth-LENGTH)<.00012 and
                 lateral2<(self.clearance+.000025)**2 and
                 np.sum((h[:2]-self.target[:2])**2)<(self.clearance+.000025)**2 and
                 self.arm.gap(d)>.012 and not seen and supported and
                 np.linalg.norm(d.qvel[-6:-3])<.002 and np.linalg.norm(d.qvel[-3:])<.2)
        a['held_ticks']=a['held_ticks']+1 if settled else 0
        withdrawn=d.site_xpos[self.arm.site,2]>self.target[2]+.014
        a['retained_ticks']=a['retained_ticks']+1 if settled and withdrawn else 0
    def move(self,xyz,gap=.0048,steps=20):
        self.xyz=np.asarray(xyz)
        self.arm.command(self.d,self.xyz,gap)
        for _ in range(steps):
            mj.mj_step(self.m,self.d)
            self.measure()
        mj.mj_fwdPosition(self.m,self.d)
        if np.any(self.d.warning.number):
            self.audit['solver_warning']=True

class AuditEnv(Insertion):
    def __init__(self,**opts):
        super().__init__(**opts)
        self.cell.__class__=AuditCell
        self.cell.clearance=self.clearance
    def step(self,action):
        o,r,t,u,info=super().step(action)
        if t or u:
            a=self.cell.audit
            ok=(not a['unphysical'] and not a['solver_warning'] and a['entered'] and
                a['bilateral_ticks']*self.dt>=.05 and a['retained_ticks']*self.dt>=.18 and a['max_overlap']<.0003)
            info['audit']=a.copy()
            info['strict_success']=bool(info['is_success'] and ok)
        return o,r,t,u,info
