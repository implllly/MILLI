"""AC-One half insertion followed by free retention on a physical female thread.
No equality or axial stop. The second task must engage a real hex key.
"""
import numpy as np
from .env import Insertion,scenario
from .audit import AuditEnv
from .pick import Pickup,ease
from .sensors import Instrument
from .tapped import Tap,GUIDE
from .cell import HEAD,LENGTH
RELEASE_DEPTH=.00580

class Half(Pickup):
    def __init__(self,*,start='held',segments=48,female_segments=None,dt=.001,
                 clearance=.00015,allowance=.00004,clock=0.,external_phase=0.,tau=None,
                 bias=.00085,spread=.006,pick_bias=.00012,walls=64,mu=.32,
                 horizon=125,reward='dense',release_depth=RELEASE_DEPTH,hold=.320,rolling=0.,spin=0.,sliding=None,core_sides=0,ccd=None,robot=None):
        assert start in ('held','pick')
        assert 0<release_depth<=GUIDE+.00005
        self.start=start
        self.release_depth=release_depth
        self.duration=hold
        self.external_phase=external_phase
        self.tap=Tap(female_segments or segments,allowance,clock,True,mu,tau if tau else max(.0005,2*dt),core_sides)
        assert abs(dt*round(.02/dt)-.02)<1.e-12
        cfg=dict(fingers='stl',thread=segments,phase=external_phase,walls=walls,
                dt=dt,clearance=clearance,tap=self.tap,bias=bias,spread=spread,reward=reward,horizon=horizon)
        if robot is not None:cfg['robot']=robot
        if self.start=='pick':Pickup.__init__(self,pick_bias=pick_bias,**cfg)
        else:AuditEnv.__init__(self,**cfg)
        self.cell.entry=.0008
        if ccd is not None:
            self.cell.m.opt.ccd_tolerance=float(ccd)
            self.cell.m.opt.ccd_iterations=120
        self.contact_options=dict(roll_um=rolling,spin_um=spin,mu=sliding)
        if rolling or spin or sliding is not None:
            from .surface import surface
            surface(self.cell,**self.contact_options)
        self.sensor=Instrument(self)
        self.dof=self.cell.q
    def reset(self,*,seed=None,options=None):
        self.sensor.reset()
        if self.start=='pick':o,info=Pickup.reset(self,seed=seed,options=options)
        else:o,info=Insertion.reset(self,seed=seed,options=options)
        self.final[2]=self.scene[2]+HEAD+LENGTH-self.release_depth
        self.prev_phi=self.potential()
        self.opened=False
        self.marks={}
        return self.obs(),info
    def potential(self):
        e,z,up=self.geometry()
        # True values shape training only. There is no reward for reaching the bottom.
        return float(-2.*(e/.001)-.40*abs(z-GUIDE)/.001+5.*np.exp(-e/.00055)+
                     7.*np.clip(z/GUIDE,0.,1.)-1.5*np.clip((1.-up)*400,0.,3.))
    def release(self):
        c=self.cell
        self.opened=True
        self.marks['trigger']=float(self.d.time)
        # Do not change the lateral command using true world coordinates.
        ref=c.xyz.copy()
        n=self.substeps
        c.move(ref,.0048,n*4)
        self.marks['open']=float(self.d.time)
        for i in range(1,7):
            c.move(ref,.0048+(.016-.0048)*ease(i/6),n)
        self.marks['retract']=float(self.d.time)
        for i in range(1,13):
            c.move(ref+[0.,0.,.016*ease(i/12)],.016,n)
        self.marks['withdrawn']=float(self.d.time)
        c.move(c.xyz,.016,round(self.duration/self.dt))
        self.marks['end']=float(self.d.time)
        return self.seated()
    def seated(self):
        e,z,up=self.geometry()
        stat=self.sensor.sm
        return bool(.00597<=z<=.0065 and up>np.cos(np.deg2rad(1.5)) and
                e<self.clearance+.000025 and stat[11]*self.dt>=.18 and
                .5<stat[21]/max(1.e-10,stat[12]*self.dt)/(.00145*9.81)<1.5 and
                self.arm.gap(self.d)>.012 and self.arm.tcp(self.d)[2]>self.scene[2]+.014)
    def certify(self,info):
        c=self.cell;s=self.sensor.sm
        a=c.audit.copy()
        p=self.sensor.finish(details=False)
        e,z,up=self.geometry()
        p.update(
            female_overlap_um=float(s[13])*1e6,liner_overlap_um=float(s[14])*1e6,
            max_depth_mm=float(s[15])*1e3,female_force_peak_N=float(s[16]),
            female_impulse_Ns=float(s[10]),female_s=float(s[9])*self.dt,
            flank_s=float(s[17])*self.dt,stable_free_s=float(s[12])*self.dt,
            stable_flank_s=float(s[11])*self.dt,guide_error_mm=float(s[18])*1e3,
            cap_error_mm=float(s[19])*1e3,final_female_z_N=float(s[20]),
            stable_mean_female_z_N=float(s[21]/max(1e-10,s[12]*self.dt)),
            stable_mean_flank_z_N=float(s[22]/max(1e-10,s[12]*self.dt)))
        # Full-seat channels inherited from the old diagnostic must not be interpreted here.
        for k in ('retained_s','aligned_retained_s','support_s'):p.pop(k)
        for k in ('held_ticks','retained_ticks'):a.pop(k)
        failed=[]
        if not info['is_success']:failed.append('not_supported')
        if self.start=='pick' and not c.has_pick:failed.append('pickup')
        if a['unphysical'] or a['solver_warning'] or a['max_overlap']>=.00030:failed.append('trajectory')
        if not a['entered'] or a['bilateral_ticks']*self.dt<.05:failed.append('entry_or_grip')
        if p['fixture_hit'] or p['other_contact']:failed.append('collision')
        if p['max_depth_mm']>6.55:failed.append('premature_threading')
        if p['iteration_limit_ticks']:failed.append('iterations')
        if p['stable_flank_s']<.18:failed.append('no_flank')
        if self.opened and p['stable_mean_flank_z_N']<.5*.00145*9.81:failed.append('no_load')
        if hasattr(c.arm,'finger_names'):
            p['non_task_contact_ticks']=int(s[25])
            p['non_task_peak_N']=float(s[26])
            if s[25]:failed.append('arm_collision')
        strict=not failed
        numerical=[]
        if p['shaft_max_overlap_um']>self.clearance*2.e5:numerical.append('shaft')
        if p['female_overlap_um']>self.tap.allowance*5.e5:numerical.append('female')
        if p['finger_max_overlap_um']>100:numerical.append('finger')
        if max(p['feed_max_overlap_um'],p['cap_max_overlap_um'])>50:numerical.append('support')
        if self.start=='pick':info['pick']=c.pick_info
        reason=info['reason']
        if self.opened:
            reason=('half_supported' if strict else 'over_inserted' if z>.0065 else
                      'rim' if z<.00597 else 'tilted' if up<=np.cos(np.deg2rad(1.5)) else
                      'unstable' if p['stable_flank_s']<.18 else 'audit')
        info.update(audit=a,profile=p,reason=reason,invalid=failed,screen=numerical,
            strict_success=strict,robust=strict and not numerical,terminal_error=e*1.e3,
            terminal_depth=z*1.e3,terminal_tilt=float(np.rad2deg(np.arccos(np.clip(up,-1.,1.)))),
            terminal_exposed_mm=(LENGTH-z)*1.e3,steps=self.i,marks=self.marks.copy(),
            duration_s=float(self.d.time))
        return info
    def step(self,action):
        if self.start=='pick' and not self.cell.has_pick:
            # No insertion step was executed. Keep the failure in every denominator.
            er,z,_=self.geometry()
            bad=dict(is_success=False,reason='pickup',scene_seed=self.seed_id,mm_best=0.,
                     mm_error=er*1e3,mm_depth=z*1e3,mm_penetration=self.cell.audit['max_overlap']*1e3)
            return self.obs(),-10.,True,False,self.certify(bad)
        o,r,t,u,info=Insertion.step(self,action)
        if t or u:
            self.certify(info)
            if info['is_success'] and not info['strict_success'] and self.mode=='dense':r-=45.
        return o,r,t,u,info
