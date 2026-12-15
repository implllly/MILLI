"""Scripted transfer and open-loop controls for contact testing. Not RL."""
from .cell import *
import json
from dataclasses import asdict,replace
from .press import smooth
def setup(k,**kw):
    opts={'ac':(17,False,-.9,-2.57),'l5':(4,True,0,-3.62),'piper':(4,True,-3.0,-3.74),'panda':(8,False,0.,-2.4)}
    beta,flip,dx,dz=opts[k]
    return replace(Setup(k,beta=beta,flip=flip,dx=dx,dz=dz,cord=1),**kw)
class Run:
 def __init__(self,a,debug=True,sub=.002):
    self.a=a;self.debug=debug
    self.m,self.d,self.c,self.r=a.m,a.d,a.c,a.r
    self.sub=sub;self.seq=[]
    self.hit={};self.peaks={};self.peak=0;self.bad=set();self.i=0
    self.limits=0
 def reset(self,h=24.,gap=26.):
    c=self.c
    self.q=self.a.reset(h,gap)
    self.tip=c.H.T@(c.start()+Z*h-c.target());self.att=np.zeros(3);self.g=gap
    if hasattr(c,'workpose_q'):self.tip=self.reltcp()
    self.observe('reset')
 def reltcp(self):return self.c.H.T@(self.r.xyz(self.d)-self.c.target())-self.c.offset()
 def observe(self,phase):
    a,d,m,c=self.a,self.d,self.m,self.c
    r=self.r
    pose=a.pose()
    self.seq.append((d.time,phase,d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),self.tip.copy(),self.att.copy(),self.g,pose,self.reltcp(),r.gap(d),d.qpos[a.il]*180/np.pi))
    dist=d.contact.dist
    if len(dist):
        maxp=-np.min(dist)*1.e6
        self.peak=max(self.peak,maxp)
        if maxp>8.:
            j=np.argmin(dist)
            name='/'.join(a.names[k]for k in d.contact.geom[j])
            self.peaks[name]=max(self.peaks.get(name,0.),round(maxp,3))
        for i,j in d.contact.geom:
            x,y=m.geom_contype[i],m.geom_contype[j]
            if (x|y)&FINGER and ((x|y)&(NEAR|FIX|JACK|TAB|CORD|BLADE|1024)and not ((x|y)&PLUG)):
                if (x|y)&(NEAR|FIX|JACK|TAB|CORD|BLADE) or (x&FINGER and y&FINGER):self.bad.add(a.names[i]+'/'+a.names[j])
    self.limits+=int(m.opt.iterations<=max(d.solver_niter))
 def log(self,phase):
    d,a=self.d,self.a
    if self.debug:
        print('%4.2f'%d.time,phase,*(v.round(3).tolist()for v in [a.pose(),self.reltcp()-self.tip]),
              'gap %.2f latch %.2f'%(self.r.gap(d),d.qpos[a.il]*180./np.pi),
              ' '.join(k for k in a.contacts()if not k.startswith('wire')),flush=True)
 def point(self,tip,gap,att,n,phase):
    r,a,c=self.r,self.a,self.c
    t=R.from_rotvec(np.deg2rad(att)).as_matrix()
    rot0=rot(-c.beta)@rot(yaw=180*int(c.flip))@r.fixed
    r.att=c.H@t@rot0
    p=c.target()+c.H@(np.asarray(tip)+t@c.offset())
    self.q=r.solve(mm(p),self.q)
    r.command(self.d,self.q,gap)
    self.tip=tip;self.g=gap;self.att=att
    if hasattr(self,"meter"):self.meter.advance(n)
    else:mj.mj_step(self.m,self.d,nstep=n)
    self.observe(phase)
 def go(self,t,phase,tip=None,gap=None,att=None,linear=False):
    p0=self.tip;g0=self.g;a0=self.att
    if tip is None:tip=p0
    if gap is None:gap=g0
    if att is None:att=a0
    n=round(t/self.sub);steps=round(t/self.m.opt.timestep);last=0
    for j in range(1,n+1):
        u=(j/n if linear else smooth(j/n));k=round(j*steps/n)
        self.point(p0+(np.asarray(tip)-p0)*u,g0+(gap-g0)*u,a0+(np.asarray(att)-a0)*u,k-last,phase)
        last=k
    self.log(phase)
 def carry(self,off=(-8,0,0),att=(0,0,0)):
    c=self.c
    p=c.H.T@(c.start()-c.target())
    self.reset()
    self.go(.25,'approach',p)
    self.go(.06,'settle')
    self.go(.14,'pregrasp',gap=10.65)
    self.go(.06,'pinch',gap=10.20)
    self.go(.105,'grasp',gap=0.)
    self.go(.06,'hold')
    self.go(.14,'clear',p+[0.,0,5.])
    self.go(.32,'lift',p+[.0,0,54])
    self.go(.06,'stabilize')
    self.go(.54,'carry',off,att=att)
    self.go(.11,'handoff')
 def push(self,off):
    self.go(.16,'align',[-3,0,0],att=(0,0,0))
    self.go(.18,'entry',[2,0,0])
    self.go(.24,'advance',[9,0,0])
    self.go(.22,'push',[13.45,0,0])
    self.go(.08,'stop')
    self.go(.15,'open',gap=24.)
    self.go(.23,'depart',self.tip+[-35,0,25])
    self.go(.16,'inspect')
 def summary(self):
    print('warnings',self.d.warning.number,'max',round(self.peak,2),'worst',sorted(self.peaks.items(),key=lambda p:-p[1])[:5],'bad',self.bad,'limit',self.limits,flush=True)
 def save(self,name):
    import numpy as np
    path=Path('experiments/rj45')/name
    path.parent.mkdir(exist_ok=True,parents=True)
    fields='time phase qpos qvel ctrl tip att grip actual fk gap tab'.split()
    np.savez_compressed(str(path)+'.npz',setup=json.dumps(asdict(self.c)),**{k:np.array(v) for k,v in zip(fields,zip(*self.seq))})
if __name__=='__main__':
    import traceback
    name=sys.argv[1]
    for k in sys.argv[3:]or ARMS:
        c=setup(k,**json.loads(sys.argv[2]));print('start',c)
        tm=time.time()
        a=Cell(c)
        s=Run(a)
        try:s.carry();s.push(None)
        except Exception:traceback.print_exc()
        if s.seq:
            s.save(name+'/'+k);s.summary()
            print('duration',round(time.time()-tm,3))
