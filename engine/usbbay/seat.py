"""Instrumented scripted contact baseline. Position PI on XYZ and joint compensation. Not RL."""
from .bring import *
class Push(Trial):
 def push(self,axis=21.,lat=32.,speed=6.,extra=.11,delay=.16,normal=0.,release=True,ff=0.,mode=0,ikgain=0.,brake_ms=0.):
    x=self.x;m=self.m;d=self.d;sw=x.active;sd=slice(x.a,x.a+6);dt=.0025
    k=round(dt/self.step);assert abs(k*self.step-dt)<1.e-9
    arm=m.body('left_link6'if x.a==0 else 'right_link16').id
    self.leg('approach',[-.60,0.,0.,0.],.39,sense=.072)
    self.leg('match',[-.60,0.,0.,0.],.105,sense=.04)
    trim=self.error.copy();zset=trim.copy();start=d.time
    depth=getattr(self.c,'depth',4.8)
    span=5.40 if depth==4.8 else depth+.60
    dur=(span+extra)/speed
    base=self.c.joints([-.60,0,0],0.)
    qoff=np.zeros(6);self.maxpress=0.
    last_position=x.pose()[0];ahead=0.
    for j in range(round((dur+delay)/dt)):
        t=(j+1)*dt
        u=min(t/dur,1.)
        p=x.pose();tcp=x.tip_pose()
        desired=np.r_[-.60+(span+extra)*u,0,0]
        e=desired-p[:3]
        e[0]=min(e[0],.8)
        if p[0]>=depth-.02:e[0]=0.
        if mode==1:e[0]=0.
        trim+=np.clip(e,[-1,-.3,-.3],[1,.3,.3])*np.r_[axis,lat,lat]*dt
        trim=np.clip(trim,[-1.5,-1.8,-1.8],[4.,1.8,1.8])
        target=desired+trim
        if brake_ms:
            # Simulated axial position derivative, no future state or hidden contact flags.
            # Subtract over-speed during the latch return, retaining the original solver.
            rate=(p[0]-last_position)/dt;last_position=p[0]
            ahead=.45*ahead+.55*np.clip(rate-speed*1.5,0.,105.)
            target[0]-=min(.72,brake_ms*.001*ahead)
        aim=self.c.joints(target,0.)
        if ikgain:
            q0=self.c.joints(desired+zset,0.)
            qoff=np.clip(qoff+dt*ikgain*(q0[:6]-d.qpos[sd]),-.013,.013)
            aim[:6]+=qoff
        if ff:
            mj.mj_jac(m,d,self.axes,self.rot,d.site(x.tip).xpos,arm)
            gain=np.clip((t-.11)*3,0.,1.)
            aim[:6]+=(self.axes[:,sd].T@H[:,0])*ff*gain/self.armK
        last=d.ctrl[sw].copy()
        for h in range(2):
            d.ctrl[sw]=last+(aim-last)*((h+1)/2)
            self.advance(m,d,nstep=k//2)
        if j%2==1:
            self.obs('seat')
            h=self.ob[-1];self.maxpress=max(self.maxpress,h[8])
            if j%60==59:print('at',round(t,3),'p',p.round(3),'trim',trim.round(3),'hold',h[6].round(2),'latch %.2f stop %.2f pins %d'%tuple(h[7:]),round(time.perf_counter()-self.clock,1),flush=True)
        assert not d.warning.number.any()
    self.old=np.r_[desired,0.]
    print('seat',x.pose(),self.ob[-1][6:],self.illegal,self.maxpress,flush=True)
    if release:
        # Ease pressure out; disengage pads laterally, lift only after clearing mould.
        self.error[:]=zset
        before=d.ctrl[sw].copy()
        target=self.c.joints(x.pose()[:3]+zset,21.)
        for j in range(42):
            s=(j+1)/42.;s=s*s*(3-2*s)
            d.ctrl[sw]=before+(target-before)*s
            self.advance(m,d,nstep=2*k)
            self.obs('release')
        self.old=desired=np.r_[x.pose()[:3],21.]
        print('release',x.pose(),self.ob[-1][6:],self.illegal,flush=True)
        self.leg('clear',np.r_[desired[:3]+[-1,0,22],24],.32)
        self.leg('withdraw',np.r_[desired[:3]+[-47.,0,33],26],.43)
        self.leg('rest',np.r_[desired[:3]+[-47.,0,33],26],.15)
def fromfile(src):
    m=json.loads((OUT/(src+'.json')).read_text())
    return Push(Design(**m['model'])).load(src)
if __name__=='__main__':
 id,src=sys.argv[1:3]
 r=fromfile(src);r.push(**json.loads(sys.argv[3]));r.save(id)
