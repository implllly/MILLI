"""Dynamic, explicitly instrumented scripted manipulation control. No hidden weld, no pose overwrite."""
from .station import *
from dataclasses import asdict
import json
from pathlib import Path
OUT=Path("experiments/usbbay/rollout")
class Trial:
 factory=Bay
 def advance(self,m,d,nstep=1):return mj.mj_step(m,d,nstep=nstep)
 def __init__(self,design):
    self.x=x=self.factory(design);m=self.m=x.m;d=self.d=x.d;self.c=design
    self.old=np.r_[self.c.source()+[0,0,19],27.]
    self.clock=time.perf_counter()
    self.step=m.opt.timestep
    self.ob=[];self.illegal=set();self.his=[];self.force=np.zeros(6)
    self.axes=np.empty((3,m.nv));self.rot=np.empty((3,m.nv))
    self.labels=np.array(x.names);self.code=np.array([self.category(k) for k in x.names])
    self.armK=m.actuator_gainprm[x.a:x.a+6,0]
    self.base=design.joints(self.old[:3],27.)
    self.ctr=0;self.peak=0.;self.error=np.zeros(3)
    self.zero=np.zeros(6);self.acc=np.zeros(6)
 def category(self,n):
    if n.endswith('pad1'):return 1
    if n.endswith('pad2'):return 2
    if n.startswith('contact'):return 3
    if n.startswith('land'):return 4
    if n.startswith('latch'):return 5
    if n.startswith('datum_stop'):return 6
    if n=='mould':return 7
    return 0
 def obs(self,move):
    x=self.x;d=self.d;m=self.m
    pad=np.zeros(2);primary=set();latch=0.;stop=0.
    for k,(i,j)in enumerate(d.contact.geom):
        a,b=self.code[i],self.code[j]
        if m.geom_contype[i]==ROBOT or m.geom_contype[j]==ROBOT:
            if 7 not in (a,b) or not(1 in (a,b)or 2 in (a,b)):
                self.illegal.add((x.names[i],x.names[j]))
        if a+b==0:continue
        mj.mj_contactForce(m,d,k,self.force)
        n=float(self.force[0])
        if (a==1 or b==1)and 7 in(a,b):pad[0]+=n
        if (a==2 or b==2)and 7 in(a,b):pad[1]+=n
        if {a,b}=={3,4} and n>.005:primary.add(x.names[i]if a==3 else x.names[j])
        if 5 in(a,b):latch+=n
        if 6 in(a,b):stop+=n
    self.ob.append([move,d.time,d.qpos.copy(),d.ctrl.copy(),x.pose(),x.tip_pose(),pad,latch,stop,len(primary)])
 def load(self,id):
    dest=OUT/id
    meta=json.loads(dest.with_suffix('.json').read_text())
    assert meta["model"]==asdict(self.c)
    a=np.load(dest.with_suffix('.npz'))
    assert not meta['illegal']
    keys='phase time qpos ctrl actual virtualTCP pads latch stop pins'.split()
    self.ob=list(zip(*(a[k] for k in keys)))
    self.old=a['old'].copy();self.error=a['error'].copy()
    mj.mj_setState(self.m,self.d,a['solver'],mj.mjtState.mjSTATE_INTEGRATION)
    mj.mj_forward(self.m,self.d)
    assert np.max(abs(self.d.qpos-a['qpos'][-1]))<1.e-12
    return self
 def leg(self,name,to,duration=.25,trim=None,force=0.,sense=0.):
    x=self.x;d=self.d;m=self.m;sw=x.active
    old=self.old.copy();end=np.array(to,float)
    n=round(duration/.005)
    if trim is None:trim=np.zeros(3)
    for j in range(n):
        a=(j+1)/n;a=a*a*a*(10.-15.*a+6.*a*a)
        u=(1.-a)*old+a*end
        p=x.pose()
        if sense:
            e=u[:3]-p[:3]
            e[0]=0.
            self.error=np.clip(self.error+np.clip(e,-.2,.2)*sense,-3.,3.)
        aim=self.c.joints(u[:3]+trim+self.error,u[3])
        if force:
            mj.mj_jac(m,d,self.axes,self.rot,d.site(x.tip).xpos,m.body('left_link6'if not x.a else 'right_link16').id)
            aim[:6]+=(self.axes[:,x.a:x.a+6].T@H[:,0])*force*a/self.armK
        if np.any(aim<m.actuator_ctrlrange[sw,0])or np.any(aim>m.actuator_ctrlrange[sw,1]):raise ValueError((name,aim))
        nstep=round(.005/self.step);count=4
        last=d.ctrl[sw].copy()
        for k in range(count):
            d.ctrl[sw]=last+(aim-last)*((k+1)/count)
            self.advance(m,d,nstep=nstep//count)
        self.obs(name)
        assert not d.warning.number.any()
    self.old=end
    h=self.ob[-1];print(name,round(d.time,3),'tip',h[5].round(3),'usb',h[4].round(3),'N',h[6].round(3),'latch %.2f stop %.2f pins %d'%tuple(h[7:]),self.illegal,'t',round(time.perf_counter()-self.clock,1),flush=True)
 def run(self,dest=-12.,speed=1.,grasp=0.,align=True):
    S=self.c.source()
    self.obs('rest')
    self.leg('down',np.r_[S,27],.35*speed)
    self.leg('grip',np.r_[S,grasp],.18*speed)
    self.leg('up',np.r_[S+[0,0,16],grasp],.28*speed)
    self.leg('transfer',[-22,0,16,grasp],.64*speed)
    self.leg('align',[dest,0,0,grasp],.36*speed)
    self.leg('steady',[dest,0,0,grasp],.17*speed,sense=.055 if align else 0.)
 def save(self,id):
    dest=OUT/id;dest.parent.mkdir(exist_ok=True,parents=True)
    keys='phase time qpos ctrl actual virtualTCP pads latch stop pins'.split()
    data={k:np.array(a)for k,a in zip(keys,zip(*self.ob))}
    state=mj.mjtState.mjSTATE_INTEGRATION
    X=np.empty(mj.mj_stateSize(self.m,state),float)
    mj.mj_getState(self.m,self.d,X,state)
    np.savez_compressed(dest.with_suffix('.npz'),**data,solver=X,old=self.old,error=self.error)
    dest.with_suffix('.json').write_text(json.dumps(dict(model=asdict(self.c),illegal=sorted(self.illegal),runtime=time.perf_counter()-self.clock,
       frames=len(self.ob),control='scripted IK + joint servos, simulated plug state for corrections',modalities='simulation'),indent=2))
if __name__=='__main__':
 r=Trial(Design(**json.loads(sys.argv[2])));r.run(**json.loads(sys.argv[3]));r.save(sys.argv[1])
