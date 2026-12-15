"""Mechanical test stand. Only the external carriers and fingers have actuators."""
from runtime_paths import native_name
from .geometry import *
from time import perf_counter
from edgekey.grade import Watch as Passive
from edgekey.gauge import axis_motor
import ctypes as ct
def classify(n):
    return {'rail_Llip':1,'rail_Rlip':2,'rail_Lb12':1,'rail_Rb12':2,'saddle':3,'toe':4,'pawl':5,'tier4':6,
            'nest_land0':8,'nest_land1':9,'grip10':10,'grip11':11,'grip20':12,'grip21':13}.get(n,0)
class Watch(Passive):
    width=48
    def __init__(self,m,c,global_frame=False):
        self.m=m;self.c=c;self.frame=global_frame
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.code=np.array([classify(k)for k in self.names],np.int32)
        self.pos=np.array([m.joint(n).qposadr.item()for n in ('free_base','flexure')]+[m.geom(n).id for n in ('grip10','grip11','grip20','grip21')],np.int32)
        self.lib=OUT/native_name('watch')
        self.fn=ct.CDLL(str(self.lib.resolve())).collect
        self.fn.argtypes=[ct.c_void_p]*4+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
def bench(c):
    a=Geometry(c);a.fixture()
    p=body(a.w,'stand',c.tcp_local(c.start))
    inertia(p,.08,[0.,0.,5.],57.,45.,22.)
    for j,key in enumerate(('dx','dy','dz')):
        axis_motor(a,p,key,np.eye(3)[j],66000.,.09,24.,-240.,240.)
    node(p,'joint',name='pitch',type='hinge',axis=(0,-1,0))
    node(a.act,'position',name='pitch',joint='pitch',kp=41.,kv=.074,ctrlrange=(-.2,.79),forcerange=(-1.4,1.4))
    for i,s in enumerate((1,-1)):
        u=body(p,'finger%d'%i,[0,s*c.start[4]*.5,0])
        inertia(u,.011,[0.,s*.4,0.],31.,4.,10.)
        a.pad(u,s)
        axis_motor(a,u,'jaw%d'%i,[0,s,0],1600.,.011,31.,-c.start[4]/2,15.)
    m=a.model()
    assert not m.neq and m.nu==6 and not m.body_gravcomp.any()
    return m
def stage(c,u):
    v=(u[4]-c.start[4])*.0005
    return np.r_[mm(c.tcp_local(u)-c.tcp_local(c.start)),math.radians(u[3]),v,v]
@dataclass(frozen=True)
class Motion:
    dt:float=.001
    pace:float=1.
    gap:float=.69
    clearance:float=44.
    pick:float=-.034
    pre:float=3.9
    angle:float=10.65
    h:float=.112
    bias:float=.053
    x:float=.044
    y:float=0.
    seat:float=-.037
    pitch:float=-.077
    proof:float=.171
    pry:float=.025
    proof_x:float=.0
    partial:float=0.
    test:bool=True
    release:bool=True
    key:bool=True
    advance:float=.5
    feed:float=1.
    dz:float=0.
    dx:float=0.
    tilt:float=0.
    up:float=52.
    delay:float=.0
    open:float=17.
    adjust:float=0.
    insertion:float=1.
def pivot(t,x,y,z):
    a=np.array([-17.5,0.,0.])
    return a-angle(t)@a+[x,y,z]
def plan(c,p):
    u=c.start.copy();point=c.pickup+[0,0,p.pick]
    def go(name,secs,v):
        nonlocal u
        n=max(1,round(secs*p.pace/p.dt));v=np.array(v)
        for i in range(1,n+1):
            t=i/n;s=t**3*(10.-15.*t+6.*t**2)
            yield name,(1.-s)*u+s*v
        u=v
    def wait(t):return go('hold',t,u.copy())
    def approach(name,secs,t,x,z):
        return go(name,secs,np.r_[pivot(t,x,y,z),t,p.gap])
    yield from go('settle',.087,u)
    yield from go('pick',.247,np.r_[point,0.,u[4]])
    yield from go('narrow',.116,np.r_[point,0.,9.94])
    yield from go('grip',.226,np.r_[point,0.,p.gap])
    yield from go('bite',.065,u)
    g=p.clearance;y=c.bay+p.y
    yield from go('lift',.366,np.r_[point[:2],g,0.,p.gap])
    yield from go('carry',.795,np.r_[pivot(p.angle,-p.pre,y,g-3.),p.angle,p.gap])
    yield from approach('approach',.350,p.angle,-p.pre,4.)
    yield from approach('lower',.243,p.angle,-p.pre,p.h)
    yield from approach('thread',.345,p.angle,p.bias if p.key else -p.pre,p.h)
    yield from approach('hang',.108,p.angle,p.bias if p.key else -p.pre,.037)
    # Keep the edge as the centre of the request, the body itself remains free.
    first=u.copy();t0=p.angle;left=p.pitch+p.partial
    n=max(1,round(.656*p.insertion*p.pace/p.dt))
    for i in range(1,n+1):
        f=i/n;s=f**3*(10.-15.*f+6.*f**2);t=t0+(left-t0)*s
        x=(p.bias*(1.-s)+p.x*s if p.key else -p.pre)+p.dx*math.sin(math.pi*s)
        z=.037*(1.-s)+p.seat*s+p.dz*math.sin(math.pi*s)
        u=np.r_[pivot(t,x,y,z),t,p.gap]
        yield 'snap',u
    yield from go('dwell',.12,u)
    touch=u.copy()
    if p.test:
        check=np.r_[p.x+p.proof_x,y,p.proof,p.pry+p.partial,p.gap]
        if not p.key:check[0]=-p.pre
        yield from go('pull',.157,check)
        yield from go('check',.092,u)
        yield from go('relax',.15,touch)
    if p.release:
        yield from go('release',.193,np.r_[u[:4],p.open])
        yield from go('free',.064,u)
        yield from go('retreat',.435,u+[0,0,p.up,0.,0.])
    yield from go('verify',.191,u)
def parse(argv):return list(map(json.loads,argv))
def problem(w,z,i=22):
    row=z[z[:,i].argmax()]
    return ('/'.join(w.names[int(k)]for k in row[i+1:i+3])+('=%.3f'%row[i])) if row[i]>.0001 else '-'
def report(w,d,z,k,elapsed):
    c=w.c;fr=frame(c,d,w.frame);h=z[:,14:18].max(0);b=z[:,18:22].mean(0)
    force=np.r_[z[:,10:14].sum(1)[-1]/2,z[:,9].mean(),z[:,8].max()*1000.,h,b,z[:,30].max(),z[:,25].max()]
    fmt=lambda v:' '.join('%6.3f'%x for x in v)
    return '%9s %s  |  %s  %s %6.2fs'%(k,fmt(fr),fmt(force),problem(w,z),elapsed)
def simulate(design=None,policy=None,name=None,detail=0):
    c=Design(**(design or {}));p=Motion(**(policy or {}))
    m=bench(c);d=mj.MjData(m);w=Watch(m,c)
    mj.mj_forward(m,d);assert not d.ncon
    blocks=list(plan(c,p));n=round(p.dt/m.opt.timestep)
    assert abs(n*m.opt.timestep-p.dt)<1.e-10
    out=np.zeros((len(blocks)*n,w.width));s=0;t0=perf_counter();end=None
    print('    stage    x      y       z     roll  pitch   yaw    clip  | grip   lift  peakQ    Lseat   Rseat   hook   clip   Zls   Zrs     Zhk   Zcl    railum  padum',flush=True)
    for j,(k,u)in enumerate(blocks):
        d.ctrl[:]=stage(c,u)
        seg=out[j*n:(j+1)*n];w.advance(d,seg)
        fault=(seg[:,22].max()>24. or seg[:,37].max()>56. or seg[:,25].max()>190. or seg[:,10:14].max()>20.)
        if j+1==len(blocks) or blocks[j+1][0]!=k or fault or (detail and j%detail==0 and k in ('thread','snap','pull','relax')):
            print(report(w,d,out[s*n:(j+1)*n],k,perf_counter()-t0),flush=True);s=j+1
        if fault:break
    if name:
        f=OUT/'stand';f.mkdir(exist_ok=True)
        with (f/(name+'.npz')).open('xb')as h:np.savez_compressed(h,w=out[:n*(j+1)],u=np.stack([v for _,v in blocks[:j+1]]),phases=[k for k,u in blocks[:j+1]],config=json.dumps([asdict(c),asdict(p)]))
    return w,out[:n*(j+1)]
if __name__=='__main__':simulate(*parse(sys.argv[1:]))
