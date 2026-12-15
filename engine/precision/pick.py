"""AC-One supply-pocket pickup, physical motion controlled with servo targets.
The transfer path is open loop and biased. The insertion policy starts AFTER transfer.
"""
import numpy as np
import mujoco as mj
from .cell import HEAD,LENGTH
from .env import Insertion
from .audit import AuditCell,AuditEnv
from .supply import ORIGIN

def ease(t):
    return t*t*t*(10+t*(-15+6*t))
class PickCell(AuditCell):
    entry=.0008
    def travel(self,stage,where,width,duration):
        start=self.xyz.copy()
        target=np.asarray(where)
        initial=self.request
        self.stage=stage
        n=max(1,round(duration/.02))
        for j in range(1,n+1):
            k=ease(j/n)
            self.request=initial+(width-initial)*k
            self.move(start+(target-start)*k,self.request,round(.02/self.m.opt.timestep))
    def init(self,*,delta,offset,target,friction):
        m,d=self.m,self.d
        dt=m.opt.timestep
        self.reset_audit()
        mj.mj_resetData(m,d)
        self.target=m.body_pos[self.hid]=target.copy()
        m.geom_friction[self.arm.pad_ids,0]=friction
        self.jig_id=m.body('feed').id
        self.jig=set(np.flatnonzero(m.geom_bodyid==self.jig_id))
        self.prev_jig=False
        self.held_time=0.
        self.clamp_seen=0
        self.lose=0
        self.support_time=0.
        self.hit=False
        self.highest=-1.
        self.stage='settle'
        self.max_follow_error=0.
        self.last_speed=np.zeros(3)
        self.lifted=False
        self.raised=False
        self.fall=False
        self.contact_clock=0.
        self.has_pick=False
        rng=np.random.default_rng([self.scene_seed,9081])
        # Fixed feeder center. Screw placement, overhead XY estimate and yaw vary independently.
        xy=rng.uniform(-.00018,.00018,2)
        xyerr=rng.uniform(-self.pick_bias,self.pick_bias,2)
        yaw=rng.uniform(-.025,.025)
        self.feed_pose=ORIGIN+np.r_[xy,HEAD+.000035]
        self.seen_feed=ORIGIN+np.r_[xy+xyerr,HEAD+.000075+offset[1]*.45]
        self.xyz=self.seen_feed+[0,0,.022]
        self.request=.016
        self.arm.reset(d,self.xyz,self.request)
        d.qpos[self.q:self.q+3]=self.feed_pose
        d.qpos[self.q+3:self.q+7]=[np.cos(yaw/2),0.,0.,np.sin(yaw/2)]
        mj.mj_forward(m,d)
        self.marks={}
        self.travel('settle',self.xyz,.016,.10)
        self.travel('approach',self.seen_feed,.016,.42)
        self.travel('settle_tcp',self.seen_feed,.016,.08)
        self.travel('close',self.seen_feed,.0048,.18)
        self.travel('grasp',self.seen_feed,.0048,.08)
        contact=self.clamp_seen*dt
        self.travel('lift',self.seen_feed+[0,0,.024],.0048,.44)
        self.travel('clearance',self.xyz,.0048,.06)
        measured_target=self.target+np.r_[self.bias2d,0.]
        dest=measured_target+np.array(delta)+[0,0,HEAD+LENGTH]
        self.travel('transfer',np.r_[dest[:2],self.xyz[2]],.0048,.66)
        self.travel('lower',dest,.0048,.26)
        self.travel('verify',dest,.0048,.10)
        h,t,n=self.pose()
        offset=float(np.linalg.norm(h-self.arm.tcp(d)))
        self.pick_info=dict(
            free_start=True,settled_support_s=self.support_time,gripped_s=contact,
            bilateral_free_s=self.held_time,clearance_mm=self.highest*1000,
            command_error_peak_mm=self.max_follow_error*1000,
            head_gap_mm=offset*1000,tip_clearance_mm=float(t[2]-self.target[2])*1000,
            jaw_collision=self.hit,lifted=self.lifted,fall=self.fall,
            lost_time_s=self.lose*dt,solver_warning=bool(self.audit['solver_warning']),
            max_overlap_mm=1000*self.audit['max_overlap'],duration_s=d.time,
            contact_before_end_s=self.contact_clock)
        self.has_pick=bool(self.support_time>=.04 and contact>=.04 and self.lifted and self.raised and
            self.held_time>=.3 and self.contact_clock>=.04 and offset<.0008 and n[2]>.995 and
            t[2]>self.target[2]+.001 and not self.hit and not self.fall and
            not self.audit['solver_warning'] and self.audit['max_overlap']<.0003)
        self.pick_info['passed']=self.has_pick
        self.stage='insertion'
        # First-passage tests for the destination start only after the transport.
        # The independent pick audit is retained, and failed transports are always counted.
        self.reset_audit()
    def measure(self):
        super().measure()
        if self.stage=='insertion':return
        d,m,dt=self.d,self.m,self.m.opt.timestep
        if self.stage not in self.marks:self.marks[self.stage]=round(d.time-dt,7)
        h,t,n=self.pose()
        gap=float(np.linalg.norm(h-self.arm.tcp(d)))
        support=False
        fingers=set()
        for i,(g,j) in enumerate(d.contact.geom):
            jig=g in self.jig or j in self.jig
            hand=g in self.fingers or j in self.fingers
            if not (jig or hand):continue
            mj.mj_contactForce(m,d,i,self.force)
            if self.force[0]<1e-5:continue
            if jig and hand:self.hit=True
            if g not in self.capands and j not in self.capands:continue
            if jig:support=True
            if hand:
                fingers.add(int(m.geom_bodyid[g if g in self.fingers else j]))
        if self.stage=='settle' and support and not fingers:self.support_time+=dt
        if self.stage in ['grasp','close'] and len(fingers)==2:self.clamp_seen+=1
        if self.stage in ['lift','clearance','transfer','lower','verify']:
            self.max_follow_error=max(self.max_follow_error,gap)
            self.highest=max(self.highest,float(t[2]-ORIGIN[2]))
            if len(fingers)==2 and not support:
                self.held_time+=dt
                self.contact_clock+=dt
                if t[2]>ORIGIN[2]+.005:self.lifted=True
                if self.stage=='transfer':self.raised=True
            else:
                self.contact_clock=0.
                self.lose+=1
            if gap>.003 or n[2]<.94:self.fall=True

class Pickup(AuditEnv):
    def __init__(self,*,pick_bias=.00012,**args):
        super().__init__(supply=True,**args)
        self.cell.__class__=PickCell
        self.cell.pick_bias=pick_bias
    def reset(self,*,seed=None,options=None):
        if seed is None:seed=int(self.np_random.integers(2**29,2**30))
        self.cell.scene_seed=int(seed)
        from .env import scenario
        self.cell.bias2d=scenario(seed,self.bias,self.spread)['bias']
        obs,info=super().reset(seed=seed,options=options)
        return obs,dict(info,pick=self.cell.pick_info)
    def step(self,a):
        if not self.cell.has_pick:
            return self.obs(),-10.,True,False,dict(strict_success=False,is_success=False,
                reason='pickup',scene_seed=self.seed_id,pick=self.cell.pick_info)
        o,r,t,u,info=super().step(a)
        if t or u:info['pick']=self.cell.pick_info
        return o,r,t,u,info
