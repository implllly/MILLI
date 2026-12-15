"""Assembly demonstration with actual joint inputs and no post-reset state writes.
Commanded coordinates are mm in the ICSP frame. Observer metrics are not controller targets.
"""
from .model import *
import time,sys
from collections import Counter
def log(x):print(' '.join(map(str,x)),flush=True)
def blend(x):return x*x*x*(10.+x*(6.*x-15.))
def snapshot(s):
    d=s.d;m=s.m;c=s.c
    p,r=s.pose()
    u=r[:2,:2];bends=np.zeros_like(PADS)
    if c.bend:bends[c.bend-1,0]=c.bend_mm
    bottom=np.c_[PADS*c.pitch/2.54+bends,np.full(6,-TAIL)]@r.T+p
    local=bottom[:,:2]-PADS
    # Centre offsets at tip plane. Test the full swept midsections separately.
    return np.r_[p,Rot.from_matrix(r).as_rotvec(degrees=True)],local,bottom[:,2]
def integrity(s):
    d=s.d;m=s.m;names=s.names;raw=np.zeros(6);grip=np.zeros(2);pins=np.zeros(6)
    board=unplanned=feed=0.;peak=0.;who='';other=''
    for k,(i,j)in enumerate(d.contact.geom):
        pair=(names[i],names[j])
        classes=(m.geom_contype[i],m.geom_contype[j])
        v=-d.contact.dist[k]*1.e6
        if v>peak:peak=v;who='/'.join(pair)
        mj.mj_contactForce(m,d,k,raw)
        F=raw[0]
        if TOOL in classes:
            key=pair[classes.index(TOOL)]
            if key.startswith('grip')and HOUSE in classes:grip[int(key[-1])]+=F
            else:unplanned+=F;other='/'.join(pair)
        elif PIN in classes:
            key=pair[classes.index(PIN)]
            pins[int(key[-1])-1]+=F
        elif LEDGE in classes and HOUSE in classes:board+=F
        elif HOUSE in classes and any(p.startswith('shelf')for p in pair):feed+=F
        elif HOUSE in classes or POST in classes:
            unplanned+=F;other='/'.join(pair)
    return np.r_[grip,pins,board,feed,unplanned,peak],who,other
class Load:
 def __init__(self,c,dt=.001,station=None):
    self.c=c;self.x=s=Station(c)if station is None else station;self.m=m=s.m;self.d=d=s.d
    self.buffer=[];self.u=np.r_[c.src+vector(18.),10.3,0.]
    self.dt=dt;self.step=m.opt.timestep;self.n=round(dt/self.step)
    assert abs(self.step*self.n-dt)<1.e-10
    self.err=np.zeros(3);self.start=time.monotonic();self.phase='init'
    self.illegal=Counter();self.commands=[];self.peak=0.;self.pen='';self.maxN=0.;self.flag='';self.stop=False
    self.keep()
 def advance(self,m,d,nstep):mj.mj_step(m,d,nstep=nstep)
 def keep(self):
    q,v,z=snapshot(self.x);a,pen,other=integrity(self.x)
    if a[-1]>self.peak:self.pen=pen;self.peak=a[-1]
    if a[-2]>.0005:self.illegal[other]+=1
    self.maxN=max(self.maxN,a[2:8].sum())
    self.buffer.append((self.phase,self.d.time,self.d.qpos.copy(),self.d.ctrl.copy(),self.x.local(),q,v,z,a))
    return q,v,z,a
 def move(self,name,target,secs,follow=0.,stopN=1.,fast=False,track=0.):
    s=self.x;c=self.c;d=self.d;m=self.m;self.phase=name
    a=self.u.copy();b=np.array(target,float);length=round(secs/self.dt)
    for i in range(length):
        u=a+blend((1.+i)/length)*(b-a)
        if follow:
            p,r=s.pose()
            err=np.clip(u[:3]-p,-.125,.125)
            self.err[:2]=np.clip(self.err[:2]+err[:2]*follow*self.dt,-.25,.25)
            if track:self.err[2]=np.clip(self.err[2]+err[2]*track*self.dt,-.12,.12)
        q=c.joints(u[:3]+self.err,u[3],u[4])
        assert np.all(q>=m.actuator_ctrlrange[s.active,0])and np.all(q<=m.actuator_ctrlrange[s.active,1])
        d.ctrl[s.active]=q
        self.commands.append(q)
        self.advance(m,d,nstep=self.n)
        if d.warning.number.any():raise RuntimeError(('solver',d.warning.number))
        x,y,z,v=self.keep()
        if (v[2:8].sum()>stopN or v[10]>.05 or v[8]>1.5)and not fast:
            self.flag='blocked' if v[2:8].sum()>stopN else 'hard_stop'
            self.stop=True;break
    self.u=u
    log([name,round(d.time,4),'xyz',x.round(4),'jaw',v[:2].round(3),'pin',v[2:8].round(3),'base',round(v[8],4),
      'offs',self.err.round(5),'maxN',round(self.maxN,3),'um',round(self.peak,2),self.pen,dict(self.illegal),self.flag,round(time.monotonic()-self.start,2)])
    return not self.stop
 def demo(self,width=6.45,dx=0.,dy=0.,angle=0.,gain=24.,track=0.,end=.024,limit=.72,over=3.0,release=True,release_gap=10.3,park=(-36.,-51.,31.),inspect=False,prescan=False):
    c=self.c;down=c.src;up=c.src+vector(18.)
    if prescan:
        scan=[('view_ready',np.r_[c.src+vector(29.),81.,0.],.45),
          ('inspect_approach',[-31.,0.,29.,81.,0.],.63),('inspect_near',[-31.,0.,6.,81.,0.],.31),
          ('before',[-31.,0.,6.,81.,0.],.18),('inspect_leave',[-31.,0.,29.,81.,0.],.31),
          ('inspect_home',np.r_[c.src+vector(29.),81.,0.],.63),('pickup_ready',np.r_[up,10.3,0.],.45)]
        for name,pt,t in scan:
            if not self.move(name,pt,t):return
    pre=[('lower',np.r_[down,10.3,0.],.30),('take',np.r_[down,width,0.],.185),
      ('hold',np.r_[down,width,0.],.08),('raise',np.r_[up,width,0.],.32),
      ('swing',np.r_[0,0,18.,width,angle],.62),('hover',np.r_[dx,dy,over,width,angle],.38)]
    for name,pt,t in pre:
        if not self.move(name,pt,t):return
    x=self.x.pose()[0]
    if abs(x[2]-over)>1. or np.linalg.norm(x[:2])>4.:self.flag='lost';return
    if not self.move('align',[dx,dy,over,width,angle],.19,gain,limit,track=track):return
    if not self.move('enter',[dx,dy,.32,width,angle],.53,gain,limit):return
    if not self.move('seat',[dx,dy,end,width,angle],.20,gain,limit):return
    if not self.move('rest',[dx,dy,end,width,angle],.10,gain,limit):return
    if release:
        self.move('release',[dx,dy,end,release_gap,angle],.19,stopN=limit,fast=True)
        self.move('clear',[dx,dy,22.,release_gap,angle],.34,stopN=limit,fast=True)
        self.move('depart',[*park,10.3,angle],.58 if inspect else .42,stopN=limit,fast=True)
        self.move('verify',[*park,10.3,angle],.32,stopN=limit,fast=True)
        if inspect:
            self.move('open_view',[*park,81.,angle],.44,stopN=limit,fast=True)
            self.move('above',[-31.,0.,29.,81.,angle],.63,stopN=limit,fast=True)
            self.move('scan',[-31.,0.,6.,81.,angle],.31,stopN=limit,fast=True)
            self.move('read',[-31.,0.,6.,81.,angle],.18,stopN=limit,fast=True)
 def save(self,tag,kw):
    path=OUT/tag
    data={k:np.asarray(v)for k,v in zip('phase time qpos ctrl tcp pose error tail force'.split(),zip(*self.buffer))}
    data['commands']=np.stack(self.commands)
    fp=path/'trace.npz'
    with fp.open('xb')as out:np.savez_compressed(out,**data)
    report=dict(id=tag,model=asdict(self.c),settings=kw,dt=self.dt,issue=self.flag,illegal=dict(self.illegal),contact_um=self.peak,pair=self.pen,max_pin_N=self.maxN,
                  seconds=time.monotonic()-self.start,model_sha=hashlib.sha256(self.x.xml.encode()).hexdigest(),trace=hashlib.sha256(fp.read_bytes()).hexdigest(),
                  mujoco=mj.__version__,steps=len(self.commands)*self.n,phase=self.phase)
    with (path/'info.json').open('x')as f:json.dump(report,f,indent=2,allow_nan=False)
    print('done',report['id'],report['steps'],report['issue'],flush=True)
def run(tag,config,kw):
    assert tag.isalnum()
    (OUT/tag).mkdir(parents=True,exist_ok=False)
    c=Config(**config);d=Load(c);d.demo(**kw);d.save(tag,kw)
if __name__=='__main__':run(sys.argv[1],json.loads(sys.argv[2]),json.loads(sys.argv[3]))
