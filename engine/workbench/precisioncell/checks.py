"""History-based scorer, running at 200 Hz independently of the 25 Hz policy.
No user code can pass a success flag. See validation for negative controls.
"""
import math
from math import pi, radians
from collections import defaultdict
import numpy as np
from .control import SAMPLE
from .scene import angle, yaw
def ticks(t):return round(t/SAMPLE)
FREES={'box','hex','disk','ring','tether'}
class Judge:
    def __init__(self,s,m,d,servo):
        self.s=s;self.m=m;self.servo=servo;self.g=s.task.goals
        self.names=tuple(m.body(int(i)).name for i in m.geom_bodyid)
        self.pad={m.geom('right_pad'+str(i)).id:i for i in (1,2)}
        self.fingers={'right_link17','right_link18'}
        self.ids={n:m.body(n).id for n in s.items}
        self.q0={n:d.xpos[k].copy()*1000 for n,k in self.ids.items()}
        self.free={n for n,v in s.items.items() if v.kind in FREES}
        self.held={};self.trace=[];self.debt=None;self.stage=0
        self.done=False;self.reason='';self.steps=0;self.stable=0;self.maxpenetration=0.
        self.contact_ticks=0;self.maxforce=0.;self.max_drift=0.
        self.part_history=[]
        self.unloaded_ticks=0;self.max_unloaded=0;self.air_gap=0.
        self.base=m.geom('mat').id
        self.rearm(d)
        self.deviation=0.
    def check_skid(self,d):
        # Avoid 200 Hz aliasing between tabletop impacts and the outer loop.
        c=d.contact
        loaded=False
        for (a,b),idx in zip(c.geom,c.efc_address):
            if idx>=0 and (a==self.base or b==self.base) and d.efc_force[idx]>.0005:
                if self.names[b if a==self.base else a]=='puck':loaded=True;break
        self.unloaded_ticks=0 if loaded else self.unloaded_ticks+1
        self.max_unloaded=max(self.max_unloaded,self.unloaded_ticks)
        self.air_gap=max(self.air_gap,d.xpos[self.ids['puck'],2]*1000-self.q0['puck'][2])
        if self.unloaded_ticks*self.m.opt.timestep>.040:self.fail('airborne')
        if self.air_gap>.25:self.fail('lifted_puck')
    def rearm(self,d):
        self.touched=False;self.pair=0;self.longest=0;self.lifted=False;self.high=-1e6
        self.pressed=False;self.down=0;self.held_for=0;self.released=0
        self.best_error=1e6;self.no_support=0;self.why='no_contact'
        self.start={n:d.xpos[k].copy()*1000 for n,k in self.ids.items()}
        self.startval={n:self.s.value(d,n)for n in self.s.items if n not in self.free}
        if self.stage<len(self.g):self.held.pop(self.g[self.stage].part,None)
    def fail(self,reason):
        if not self.reason:self.reason=reason
    def contacts(self,d):
        touch=defaultdict(int);support=defaultdict(set)
        finger=False;fn=0.
        if not d.ncon:return touch,support,False
        c=d.contact
        self.maxpenetration=max(self.maxpenetration,-1000*float(c.dist.min()))
        if self.maxpenetration>.70:self.fail('penetration')
        ids=c.efc_address
        f=d.efc_force[ids] if d.nefc else np.zeros(len(ids))
        for (a,b),force,ix in zip(c.geom,f,ids):
            if ix<0 or force<.0005:continue
            x=self.names[a];y=self.names[b]
            if x in self.fingers or y in self.fingers:
                finger=True
                other=y if x in self.fingers else x
                bit=self.pad.get(a,self.pad.get(b,4))
                if force>=.003:touch[other]|=bit
                fn+=force
            else:
                support[x].add(y);support[y].add(x)
        if finger:self.contact_ticks+=1
        self.maxforce=max(self.maxforce,fn)
        if fn>55.:self.fail("overload")
        return touch,support,finger
    def static(self,g,d,support):
        n=g.part
        if g.op=='press':return self.s.value(d,n)<.0012
        if g.op in ('slide','spin','hinge'):
            err=abs(self.s.value(d,n)-self.s.travel[n][g.dest])
            if g.op=='slide':return err<(.0035,.002,.001)[self.s.level]
            return err<radians((7,4,2)[self.s.level])
        item=self.s.items[n]
        dst=self.s.dest(d,g.dest)
        j=self.ids[n];p=d.xpos[j]*1000
        if any(x not in support[n]for x in dst.support):return False
        err=math.hypot(p[0]-dst.at[0],p[1]-dst.at[1])
        if err>dst.tol or abs(p[2]-item.height/2-dst.at[2])>.85:return False
        mat=d.xmat[j].reshape(3,3)
        if mat[2,2]<.9975:return False
        if dst.angular and abs(angle(yaw(mat)-dst.a,pi))>radians(dst.angular):return False
        return True
    def speed_ok(self,n,d):
        if n not in self.free:
            i=self.m.body(self.ids[n]).dofadr[0]
            return abs(d.qvel[i])<(.035 if n in ('dial','cover') else .006)
        if self.s.items[n].kind=='tether':
            vel=d.cvel[self.ids[n]]
            return np.max(abs(vel[3:]))<.009 and np.max(abs(vel[:3]))<.28
        i=self.m.body(self.ids[n]).dofadr[0]
        return np.max(np.abs(d.qvel[i:i+3]))<.009 and np.max(np.abs(d.qvel[i+3:i+6]))<.28
    def sample(self,g,d,touch,support,finger):
        n=g.part;j=self.ids[n];s=self.s
        p=d.xpos[j]*1000
        bit=touch[n]
        if bit&3:self.touched=True
        if bit&3==3:self.pair+=1
        else:self.pair=0
        self.longest=max(self.pair,self.longest)
        clear=not finger and d.site_xpos[self.servo.site,2]*1000>p[2]+15.
        if g.op=='hinge':
            q=p+d.xmat[j].reshape(3,3)@s.items[n].axis
            clear=not finger and d.site_xpos[self.servo.site,2]*1000>q[2]+13.
        if g.op in ('place','push'):
            delta=p[2]-self.start[n][2]
            self.high=max(self.high,delta)
            if self.pair>=ticks(.04) and delta>12. and not support[n]:self.lifted=True
            dst=s.dest(d,g.dest)
            err=math.hypot(*(p[:2]-dst.at[:2]))
            self.best_error=min(self.best_error,err)
            if g.op=='push':
                if delta>.25 or d.xmat[j,8]<.986:self.fail('lifted_puck')
                self.no_support=0 if 'bench' in support[n]else self.no_support+1
                # Two closed fingertips pushing from the same side do not form an opposing grasp.
                if self.pair>=ticks(.015) and d.qpos[6]+d.qpos[7]>.016:self.fail('pinched_puck')
                if self.stage<len(self.g)-1:clear=True
            elif not self.lifted:
                self.why=('no_lift' if self.longest>=ticks(.04)else 'no_grasp') if self.touched else 'no_contact'
                return False
            if not self.touched:return False
            if not self.static(g,d,support):
                self.why='off_target' if err>dst.tol else 'no_seat'
                return False
        elif g.op in ('slide','spin','hinge'):
            if self.longest<ticks(.030):
                self.why='no_grasp' if self.touched else 'no_contact'
                return False
            if not self.static(g,d,support):
                self.why='angle' if g.op in ('spin','hinge')else 'travel'
                return False
        elif g.op=='press':
            travel=s.value(d,n)
            if travel>=.0043 and bit&3:self.down+=1
            else:self.down=0
            self.held_for=max(self.held_for,self.down)
            if self.down>=ticks(.5 if g.dest=='hold'else .035):self.pressed=True
            if not self.pressed:
                if self.touched:self.why='press_duration'
                return False
            if travel>.00115:self.why='not_released';return False
            if g.dest=='tap' and self.held_for>=ticks(.45):self.fail("tap_too_long")
        else:raise ValueError(g)
        if not clear:self.why='no_withdrawal';return False
        if not self.speed_ok(n,d):self.why='moving';return False
        self.why='dwell'
        return True
    def observe(self,d):
        if self.reason or self.done:return
        self.steps+=1
        if not np.isfinite(d.qpos).all() or d.warning.number.any():self.fail("solver");return
        touch,support,finger=self.contacts(d)
        if self.reason:return
        g=self.g[self.stage] if self.stage<len(self.g) else None
        active=g.part if g else ''
        for n,j in self.ids.items():
            if n in self.free:
                if d.xpos[j,2]<.004:self.fail('drop')
                if n!=active and not (n=='fuse' and active=='drawer'):
                    drift=float(np.max(abs(d.xpos[j]*1000-self.start[n])))
                    self.max_drift=max(self.max_drift,drift)
                    if drift>4.:self.fail('collateral_'+n)
            elif n!=active:
                t=self.s.items[n].kind
                dif=abs(self.s.value(d,n)-self.startval[n])
                if dif>(.09 if t in ('dial','hinge') else .003):self.fail('out_of_order_'+n)
            if n!=active and touch[n]&3:self.fail('wrong_contact_'+n)
        if self.reason:return
        if g is not None:
            ok=self.sample(g,d,touch,support,finger)
            self.released=self.released+1 if ok else 0
            dwell=.04 if g.op=='push' and self.stage<len(self.g)-1 else .10
            if self.released>=ticks(dwell):
                self.trace.append(dict(event=str(g),at_s=self.steps*SAMPLE,bilateral_ms=self.longest*5,
                    rise_mm=round(self.high,3) if self.high>-100 else None,press_ms=self.held_for*5))
                self.held[g.part]=g;self.stage+=1
                self.rearm(d)
            return
        good=(not finger and all(self.static(v,d,support) and self.speed_ok(k,d) for k,v in self.held.items()))
        self.stable=self.stable+1 if good else 0
        if self.stable>=ticks(.20):self.done=True
    def report(self):
        detail=self.reason or ('success' if self.done else 'unstable_final' if self.stage==len(self.g) else self.why)
        return dict(success=int(self.done and not self.reason),reason=detail,completed=self.stage,
            required=len(self.g),events=self.trace,max_penetration_mm=round(self.maxpenetration,5),
            max_finger_load_n=round(self.maxforce,4),contact_s=self.contact_ticks*SAMPLE,
            unloaded_ms=round(self.max_unloaded*self.m.opt.timestep*1000,3),air_gap_um=round(self.air_gap*1000,2),
            blocked=self.servo.blocked,collateral_mm=round(self.max_drift,4))
