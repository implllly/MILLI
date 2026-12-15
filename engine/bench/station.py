"""Open-arm locator insertion. No threads, no snapping, no force injection.

This matrix is separate from M3 half insertion. A common holder is fully seated
with an aligned, freely loaded flange. The action adds commanded yaw at 50 Hz.
The observation contains nominal local pose, biased angular alignment and
averaged gripper contact loads. No per-step truth error or reward enters actors.
"""
import numpy as np
from gymnasium import spaces
from precision.env import Insertion
from precision.half import Half
from precision.pick import Pickup
from precision.audit import AuditEnv
from precision.cell import LENGTH,HEAD
from precision.sensors import Instrument
from precision.surface import surface
from .parts import Part
from .robots import Rig

DA=np.deg2rad(.8)
def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi

class Station(Half):
    def __init__(self,arm='l5',kind='round',*,start='held',n=72,dt=.00025,
             clearance=.00015,yaw_range=10.,yaw_bias=1.,bias=.00085,spread=.006,
             pick_bias=.00012,horizon=160,reward='dense',hold=.32,release_depth=.01165,
             mu=.32,mode='precision',rolling=10.,spin=10.):
        assert start in ('held','pick') and abs(round(.02/dt)*dt-.02)<1e-12
        assert 0.<release_depth<LENGTH and 0<=yaw_range<=20 and 0<=yaw_bias<=10
        assert .18<=hold<=1. and reward in ('dense','sparse')
        self.start=start
        self.duration=hold
        self.release_depth=release_depth
        self.part=Part(kind,n)
        self.y_range=np.deg2rad(yaw_range if kind!='round' else 0.)
        self.y_bias=np.deg2rad(yaw_bias if kind!='round' else 0.)
        cfg=dict(clearance=clearance,dt=dt,bias=bias,spread=spread,horizon=horizon,
               reward=reward,robot=Rig(arm,mode),part=self.part)
        if start=='pick':Pickup.__init__(self,pick_bias=pick_bias,**cfg)
        else:AuditEnv.__init__(self,**cfg)
        self.arm_name=arm
        c=self.cell
        c.entry=.0008
        c.m.opt.ccd_tolerance=1.e-10
        c.m.opt.ccd_iterations=120
        self.weight=float(c.m.body_mass[c.sid]*9.81)
        surface(c,rolling,spin,mu)
        self.sensor=Instrument(self)
        self.action_space=spaces.Box(-1.,1.,(4,),np.float32)
        self.observation_space=spaces.Box(-20.,20.,(24,),np.float32)
    def reset(self,*,seed=None,options=None):
        if seed is None:seed=int(self.np_random.integers(2**29,2**30))
        rng=np.random.default_rng([seed,140393])
        self.angle=rng.uniform(-self.y_range,self.y_range)
        self.angle_seen=self.angle+rng.uniform(-self.y_bias,self.y_bias)
        c=self.cell
        c.m.body_quat[c.hid]=[np.cos(self.angle/2),0.,0.,np.sin(self.angle/2)]
        self.yaw=self.prev_turn=0.
        self.arm.turn(0.)
        o,info=Half.reset(self,seed=seed,options=options)
        np.testing.assert_allclose(c.d.xmat[c.hid,0:2],[np.cos(self.angle),-np.sin(self.angle)],atol=1e-10)
        return o,info
    def rotation(self):return self.d.xmat[self.cell.sid].reshape(3,3)
    def part_yaw(self):
        R=self.rotation()
        return np.arctan2(R[1,0],R[0,0])
    def obs(self):
        # Six-axis contact resultant of the fingertip bodies, evaluated using
        # current contact records only. 4 ms trailing box filter, torque rescale.
        f=self.sensor.last[-max(1,round(.004/self.dt)):].mean(axis=0)
        x=np.r_[Insertion.obs(self),wrap(self.part_yaw()-self.angle_seen)/.1,
                wrap(self.yaw-self.angle_seen)/.1,self.prev_turn,f*[5,5,5,1000,1000,1000]]
        return np.clip(x,-20.,20.).astype(np.float32)
    def potential(self):
        scale=0. if self.part.kind=='round' else .25
        return float(Insertion.potential(self)-scale*abs(wrap(self.part_yaw()-self.angle))/.02)
    def step(self,action):
        action=np.asarray(action,float)
        if action.shape!=(4,) or not np.isfinite(action).all():raise ValueError('invalid XYZ yaw action')
        self.prev_turn=float(np.clip(action[3],-1,1))
        self.yaw=float(np.clip(self.yaw+DA*self.prev_turn,-np.deg2rad(24),np.deg2rad(24)))
        self.arm.turn(self.yaw)
        return Half.step(self,action[:3])
    def load_ratio(self):
        v=self.sensor.sm
        return float(v[27]/(max(1.,v[8])*self.dt*self.weight))
    def seated(self):
        return bool(Insertion.seated(self) and self.sensor.sm[8]*self.dt>=.18 and
                    .5<self.load_ratio()<1.5 and self.arm.tcp(self.d)[2]>self.scene[2]+.014)
    def certify(self,info):
        c=self.cell;s=self.sensor.sm
        a=c.audit.copy()
        p=self.sensor.finish(details=False)
        e,z,up=self.geometry()
        margin=self.part.exit_margin_mm(self.cell.pose()[0],self.rotation(),c.target,
                                          self.angle,self.clearance*1.e3)*1000
        p.update(max_depth_mm=float(s[28])*1.e3,final_cap_load_N=float(s[29]),
              non_task_contact_ticks=int(s[25]),non_task_peak_N=float(s[26]),
              weight_N=self.weight,flange_load_ratio=self.load_ratio(),margin_um=margin)
        failed=[]
        if not info['is_success']:failed.append('not_seated')
        if self.start=='pick':
            info['pick']=c.pick_info
            if not c.has_pick:failed.append('pickup')
        if a['unphysical'] or a['solver_warning'] or a['max_overlap']>=.0003:failed.append('trajectory')
        if not a['entered'] or p['bilateral_s']<.05:failed.append('entry_or_grip')
        if p['aligned_retained_s']<.18:failed.append('retention')
        if not .5<p['flange_load_ratio']<1.5:failed.append('load')
        if p['fixture_hit'] or p['other_contact'] or s[25]:failed.append('collision')
        if p['max_depth_mm']>12.15:failed.append('overtravel')
        if p['iteration_limit_ticks']:failed.append('iterations')
        if margin<-25:failed.append('interference')
        strict=not failed
        numerical=[]
        if p['shaft_max_overlap_um']>self.clearance*2e5:numerical.append('shaft')
        if p['finger_max_overlap_um']>100:numerical.append('finger')
        if max(p['feed_max_overlap_um'],p['cap_max_overlap_um'])>50:numerical.append('support')
        reason=info['reason']
        if self.opened:
            reason=('seated' if strict else 'rim' if z<.01188 else 'tilted' if up<=np.cos(np.deg2rad(1.5))
                else 'unstable' if p['aligned_retained_s']<.18 else 'audit')
        info.update(arm=self.arm_name,part=self.part.kind,clearance_um=self.clearance*1e6,
            audit=a,profile=p,reason=reason,invalid=failed,screen=numerical,
            strict_success=strict,robust=strict and not numerical,terminal_error=e*1e3,
            terminal_depth=z*1e3,terminal_tilt=float(np.rad2deg(np.arccos(np.clip(up,-1.,1.)))),
            yaw_deg=float(np.rad2deg(self.angle)),
            yaw_error_deg=float(np.rad2deg(wrap(self.part_yaw()-self.angle))),
            joint_saturations=c.arm.sat,steps=self.i,marks=self.marks.copy(),duration_s=float(self.d.time))
        return info
