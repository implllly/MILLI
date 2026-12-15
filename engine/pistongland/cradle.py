"""Two concave, undercut pads lift a real elastic loop from its land without anchors.
If it leaves the jaws, there is no controller logic keeping it aloft.
"""
from .sleeve import *
@dataclass(frozen=True)
class Track(Seal):
    tau:float=31.
    compliance:float=.72
    bay:float=17.8
    clearance:float=.054
    reach_deg:float=67.
    radial:int=16
    jaw_mu:float=.51
    trap:float=51.
    lip_flat:float=.135
    cut:int=4
    axial:float=0.
    feed_pitch:float=96.
    feed_back:float=2.
    feed_h:float=2.8
    platform:float=14.16
    skew:float=0.
    view_l:float=0.
    view_r:float=0.
    @property
    def pickup(self):return np.array([self.feed_pitch,self.feed_back,self.feed_h])
    @property
    def release(self):return np.array([0.,0.,self.start])
    def guard(self):
        super().guard()
        assert 0.<=self.clearance<=.25 and 19.<self.reach_deg<84. and 1<=self.cut<=9
        assert 12.8<self.platform<14.5 and 5.<self.trap<=69. and self.radial>=8
class Shoes(Press):
    def pad(self,p,j,sign,opposite=PETAL|PRESS|MOUNT):
        c=self.c
        cat=PADP if j==0 else PADM
        mask=HUB|RUB|FEED|FRAME|TABLE|opposite
        a=math.radians(c.reach_deg);t=np.linspace(-a,a,c.radial+1)
        b=math.radians(c.trap);v=np.linspace(-b,b,c.cut+1)
        # Circumscribed chords of a circular recess. The opening is narrow at the shoulders.
        h=(c.r0+c.clearance)/math.cos(.5*(v[1]-v[0]))
        radial=13.75+h*np.cos(v)
        z=h*np.sin(v)
        face=np.transpose([radial,z])
        if c.lip_flat:
            face=np.vstack([[radial[0],z[0]-c.lip_flat],face,[radial[-1],z[-1]+c.lip_flat]])
        co=math.cos(a/c.radial)
        for k in range(c.radial):
            for i,((r,l),(u,w))in enumerate(zip(face,face[1:])):
                points=[(rho*math.sin(angle)/co,sign*(rho*math.cos(angle)/co-c.bay),height)
                    for angle in t[k:k+2]for rho,height in ((r,l),(u,w),(17.26,l),(17.26,w))]
                label=f'track{j}_{k}_{i}'
                create(self.assets,'mesh',name=label,vertex=mm(points).ravel(),inertia='convex')
                self.geom(p,label,'mesh',cat,mask,c.jaw_mu,mesh=label)
        self.geom(p,f'support{j}','box',cat,mask,c.jaw_mu,
                  pos=mm([0.,sign*(17.34-c.bay),3.16]),size=mm([4.7,1.17,4.13]))
    def nest(self,p):
        c=self.c
        self.geom(p,'carrier','cylinder',FEED,RUB|ARM|JAW|PETAL|PRESS|MOUNT,.37,
             pos=mm([0.,0.,-c.r0-2.86]),size=mm([c.platform,2.86]))
        self.geom(p,'brace','cylinder',FEED,RUB|ARM|JAW|PETAL|PRESS|MOUNT,.21,
             pos=mm([0.,0.,-c.r0-11.9]),size=mm([20.58,6.18]))
        self.geom(p,'boss','cylinder',FEED,RUB|ARM|JAW|PETAL|PRESS|MOUNT,.19,
             pos=mm([0.,0.,-c.r0+1.11]),size=mm([11.88,1.11]))
@dataclass(frozen=True)
class Transfer:
    start:float=9.
    open:float=22.
    delta:float=.0
    x:float=.0
    y:float=.0
    z:float=.0
    above:float=28.
    h:float=.225
    u:float=0.
    v:float=0.
    speed:float=1.
    lower:float=.165
    mode:str='carry'
    stop:bool=False
    kp:float=14900.
    joint:float=22000.
    kd:float=64.
    finger_damping:float=42.
    mass:float=.092
    shoe:float=.022
def plan(c,p):
    now=np.r_[c.pickup+[0.,0.,p.start],2.*p.open]
    def leg(name,T,target):
        nonlocal now
        length=round(T*1000*p.speed)
        for j in range(length):
            u=(j+1)/length
            yield name,now+(target-now)*(u**3*(10.+u*(6.*u-15.)))
        now=target
    A=c.pickup+[p.x,p.y,p.z];B=c.release+[p.u,p.v,p.h]
    def g(d):return 2.*(c.bay+d)
    yield from leg('reset',.063,now)
    yield from leg('approach',.217,np.r_[A,2.*p.open])
    yield from leg('capture',.181,np.r_[A,g(p.delta)])
    yield from leg('settle',.038,now)
    yield from leg('extract',.171,np.r_[A+[0.,0.,5.],g(p.delta)])
    if p.mode=='test':
        yield from leg('hold',.042,now)
        return
    yield from leg('lift',.263,np.r_[A[:2],p.above,g(p.delta)])
    yield from leg('carry',.683,np.r_[B[:2],p.above,g(p.delta)])
    yield from leg('lower',.289,np.r_[B+[0.,0.,3.41],g(p.delta)])
    yield from leg('place',.189,np.r_[B,g(p.delta)])
    yield from leg('held',.041,now)
    if p.stop:return
    yield from leg('let_go',p.lower,np.r_[B,2.*p.open])
    yield from leg('free',.094,now)
    yield from leg('leave',.247,np.r_[B[:2],p.above,2.*p.open])
    yield from leg('inspect',.121,now)
class Shuttle(Unit):
    def __init__(self,c,p):
        a=Shoes(c)
        base=create(a.w,'body',name='piston');a.piston(base)
        tray=create(a.w,'body',name='nest',pos=mm(c.pickup));a.nest(tray)
        top=c.pickup+[0.,0.,p.start];u=create(a.w,'body',name='jaw',pos=mm(top))
        create(u,'inertial',mass=p.mass,pos='0 0 0',diaginertia=[1.65e-5]*3)
        actuator=create(a.root,'actuator')
        for i,axis in enumerate(np.eye(3)):
            name='move'+str(i)
            create(u,'joint',type='slide',axis=axis,name=name)
            create(actuator,'position',joint=name,kp=p.kp,kv=p.kd,forcelimited='true',forcerange=[-30.,30.])
        for j,sign in enumerate((1,-1)):
            name='side'+str(j)
            s=create(u,'body',name=name,pos=mm([0.,sign*p.open,0.]))
            create(s,'inertial',mass=p.shoe,pos=mm([0.,-4.*sign,3.1]),diaginertia=[1.54e-6,2.9e-6,3.73e-6])
            create(s,'joint',type='slide',axis=[0.,sign,0.],name=name)
            a.pad(s,j,sign)
            create(actuator,'position',joint=name,kp=p.joint,kv=p.finger_damping,forcelimited='true',forcerange=[-15.,15.])
        a.ring(c.pickup+[0.,0.,.0005])
        self.boot(a,[0.,0.,0.])
        if self.d.ncon:raise ValueError(('initial overlap',self.d.ncon))
        self.zero=np.r_[top,p.open,p.open]
        self.gravity=c.gravity*(p.mass+2.*p.shoe)/p.kp
    def command(self,v):
        q=mm(np.r_[v[:3],.5*v[3],.5*v[3]]-self.zero)
        q[2]+=self.gravity
        return q
def prototype(key,seal=None,program=None):
    c=Track(**(seal or{}));p=Transfer(**(program or{}))
    folder=OUT/'transfer';folder.mkdir(exist_ok=True)
    fn=folder/(key+'.npz');assert not fn.exists()
    a=Shuttle(c,p);d=a.d;seq=list(plan(c,p));dt=round(.001/c.dt)
    z=np.empty((len(seq),dt,96));history=[];start=perf_counter();prior='';fault=''
    print(key,c.n,a.m.ngeom,dt,flush=True)
    for j,(phase,u)in enumerate(seq):
        d.ctrl[:]=a.command(u)
        try:a.meter.advance(d,z[j])
        except ArithmeticError as ex:
            fault=str(ex);print('solver check',j,fault,flush=True)
            break
        grip=d.qpos[:5]*1.e3+a.zero
        history.append(np.r_[d.time,grip,d.ctrl,d.qpos])
        r=z[j];end=r[-1];pos=end[16:19]*1.e3
        if r[:,27].max()>.00024:fault='depth'
        if r[:,7].max()>1.25:fault='stretch'
        if r[:,6].min()<.855:fault='fold'
        if r[:,79].max()>.21:fault='incident'
        if r[:,12].max()>8.**2:fault='speed'
        if phase in ('extract','lift','carry','lower','place')and np.linalg.norm(pos-grip[:3])>1.8:fault='lost'
        if phase!=prior or j%87==0 or j+1==len(seq)or fault:
            print(j,phase,'jaw',grip.round(3),'part',pos.round(4),'a',round(np.arccos(np.clip(end[24],-1.,1.))*180/np.pi,3),
                  'N',end[[42,44,46,34,79]].round(5),'um',round(r[:,27].max()*1.e6,3),fault,flush=True)
            if r[:,79].max()>.01:print([a.m.geom(int(v)).name for v in r[r[:,79].argmax(),81:83]],flush=True)
        prior=phase
        if fault:break
    n=len(history);wall=perf_counter()-start
    print('duration',key,n,fault,round(wall,3),flush=True)
    if n:
        d0=z[:n]
        with fn.open('xb')as h:np.savez_compressed(h,source=json.dumps({s:sha(s)for s in ['pistongland/cradle.py','pistongland/sleeve.py','pistongland/model.py',str(a.meter.dll)]}),
             seal=json.dumps(asdict(c)),program=json.dumps(asdict(p)),history=np.stack(history),phases=[k for k,u in seq[:n]],
             avg=d0.mean(1),low=d0.min(1),high=d0.max(1),raw=hashlib.sha256(d0.data).hexdigest(),fault=fault,wall=wall)
if __name__=='__main__':prototype(sys.argv[1],**(json.loads(sys.argv[2])if len(sys.argv)>2 else{}))
