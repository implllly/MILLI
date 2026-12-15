"""Servo-driven component qualification. Seven external axis actuators only. No card/cam drive."""
from .geometry import *
from pathlib import Path
from time import perf_counter
import sys,json,hashlib
OUT=Path('experiments/edgekey/gauge')
def length(x):return np.linalg.norm(x)
def axis_motor(a,p,key,u,k,weight,limit,lo,hi):
    node(p,'joint',name=key,type='slide',axis=u)
    node(a.act,'position',name=key,joint=key,kp=k,kv=1.8*math.sqrt(k*weight),forcerange=(-limit,limit),ctrlrange=mm([lo,hi]))
def striker(c,t,h=5.135,clear=1.50):
    a=pin_angle(c,t)
    return c.pivot+[3.8*math.cos(a)-clear*math.sin(a),3.8*math.sin(a)+clear*math.cos(a),h]
def gauge(c):
    a=Geometry(c);base=body(a.w,'fixture')
    a.socket(base);a.latch(base);a.tray(base)
    a.free(c.source)
    p=body(a.w,'rack',toolpose(c,c.source,0.))
    # low tip inertia lightweight fixture with measured force limits at each axis
    inertia(p,.029,[0,0,2.84],32.,33.,6.)
    for j,key in enumerate(('dx','dy','dz')):
        axis_motor(a,p,key,np.eye(3)[j],89000.,.055,14.,-85.,85.)
    node(p,'joint',name='pitch',type='hinge',axis=(0,1,0))
    node(a.act,'position',name='pitch',joint='pitch',kp=23.,kv=.023,ctrlrange=(-.16,.78),forcerange=(-.54,.54))
    for i,s in enumerate((1,-1)):
        b=body(p,'finger%d'%i,[0,14.*s,0.])
        inertia(b,.0079,[0.,1.7*s,2.65],34.,3.,5.);a.clamp(b,i)
        axis_motor(a,b,'jaw%d'%i,[0.,s,0.],36500.,.008,12.,-5.,5.)
    p=body(a.w,'operator',striker(c,0.,14.))
    inertia(p,.0034,[0,0,4.3],1.35,1.35,7.5);a.rod(p)
    for j,key in enumerate(('px','py','pz')):
        axis_motor(a,p,key,np.eye(3)[j],10500.,.0034,3.8,-22.,22.)
    m=a.model()
    assert m.nu==9 and all(m.joint(u).name in ('dx','dy','dz','pitch','jaw0','jaw1','px','py','pz')for u in m.actuator_trnid[:,0])
    return m
@dataclass(frozen=True)
class Motion:
    angle:float=25.
    tight:float=21.68
    deep:float=.048
    slope:float=.0204
    dx:float=.0
    row:float=0.
    z:float=.0
    center:float=2.946
    seat:float=2.950
    press:float=.016
    fulcrum:float=1.595
    release:bool=True
    lock:bool=True
    pace:float=1.
    dt:float=.0005
def lead(p,t):
    x=-p.deep-p.slope*t
    z=p.center-(x+p.fulcrum)*math.tan(math.radians(t))
    return np.array([x+p.dx,p.row,z+p.z])
def path(c,p):
    h=14.
    finger=p.tight
    initial=np.r_[c.source,0.,28.,striker(c,0.,h)]
    u=initial.copy()
    def move(name,dur,next=None,curve=None):
        k=max(1,round(p.pace*dur/p.dt));start=u.copy()
        for j in range(1,k+1):
            v=j/k;v=v**3*(10.-15.*v+6.*v*v)
            if next is not None:u[:len(next)]=np.array(next)*v+start[:len(next)]*(1.-v)
            if curve is not None:curve(u,v)
            yield name,u.copy()
    yield from move('rest',.021)
    yield from move('grip',.061,[*c.source,0.,finger])
    yield from move('hold',.018)
    yield from move('lift',.105,[*(np.array(c.source)+[0.,0.,9.5]),0.,finger])
    f=lead(p,p.angle)
    above=f-6.45*axis(p.angle)
    yield from move('cross',.29,[*(above+[0.,0.,7.2]),p.angle,finger])
    yield from move('aim',.114,[*above,p.angle,finger])
    yield from move('entry',.195,[*f,p.angle,finger])
    yield from move('pause',.015)
    def down(u,v):
        t=p.angle*(1.-v)
        u[:4]=np.r_[lead(p,t),t]
    yield from move('fold',.363,curve=down)
    yield from move('seat',.060,[-p.deep+p.dx,p.row,p.seat+p.z,p.press,finger])
    yield from move('dwell',.023)
    if p.lock:
        yield from move('lower',.090,[*u[:5],*striker(c,0.,clear=1.75)])
        def lock(u,v):u[5:]=striker(c,(c.swing+.42)*v,clear=1.447)
        yield from move('turn',.34,curve=lock)
        yield from move('wait',.025)
        yield from move('off',.036,[*u[:5],*striker(c,c.swing,clear=1.87)])
        yield from move('retract',.09,[*u[:5],*striker(c,c.swing,h,1.87)])
    if p.release:
        yield from move('release',.074,[*u[:4],29.])
        yield from move('clear',.157,[*(u[:3]+[0.,0.,14.]),u[3],29.])
        yield from move('settle',.127)
def controls(c,u):
    return np.r_[mm(toolpose(c,u[:3],u[3])-toolpose(c,c.source,0.)),math.radians(u[3]),mm([u[4]/2.-14.]*2),mm(u[5:]-striker(c,0.,14.))]
def pose(c,d,transform=False):
    b=d.body('card');g=1000*b.xpos;Q=b.xmat.reshape(3,3)
    if transform:g,Q=c.R.T@(g-c.at),c.R.T@Q
    r=Rot.from_matrix(Q@np.diag([1,c.side,c.side])).as_euler('xyz',degrees=True)
    return np.r_[g,r,np.rad2deg(d.joint('turn').qpos),d.joint('leaf_cam').qpos*1000]
def inspect(m,d,names):
    loads=np.zeros(15);pin=set();worst=0.;top=None
    for i in range(d.ncon):
        f=np.empty(6);mj.mj_contactForce(m,d,i,f)
        if f[0]<1.e-5:continue
        a,b=d.contact[i].geom;u,v=names[a],names[b]
        if -d.contact[i].dist>worst:worst=-d.contact[i].dist;top=(u,v)
        for j,n in enumerate((u,v)):
            if n.startswith('edge'):loads[int(n[4])*2+int(n[5])]+=f[0]
            if n in ('boss','axle','shoe_contact','pusher','locator'):loads[4+('boss','axle','shoe_contact','pusher','locator').index(n)]+=f[0]
            if n.startswith('point'):
                right=(u,v)[1-j]
                if right=='pad'+n[-2:]:
                    pin.add(n);loads[10+int(n[-2:])%2]+=f[0]
                else:loads[12]+=f[0]
            if n.startswith(('bed','ceiling','stop','backwall','endcap','wing')):loads[13]+=f[0]
    loads[9]=len(pin);loads[14]=1.e6*worst
    return loads,top
def run(tag,model=None,motion=None,stop=None):
    assert tag.isalnum()
    c=Design(**(model or {}));p=Motion(**(motion or {}))
    s=OUT/tag;s.mkdir(parents=True,exist_ok=False)
    a=gauge(c);d=mj.MjData(a);mnames=[a.geom(i).name for i in range(a.ngeom)]
    n=round(p.dt/a.opt.timestep);assert abs(n*a.opt.timestep-p.dt)<1.e-9
    keys=list(path(c,p));t0=perf_counter()
    control=np.array([controls(c,u)for k,u in keys])
    assert (control>=a.actuator_ctrlrange[:,0]).all() and (control<=a.actuator_ctrlrange[:,1]).all()
    print('cell',a.ngeom,a.nq,a.nv,a.nu,n,len(keys),flush=True)
    q=[];v=[];j0=0;peak=0.;mp=None;loads=[]
    src={k:hashlib.sha256(Path('edgekey',k).read_bytes()).hexdigest()for k in ('geometry.py','form.py','gauge.py')}
    (s/'config.json').write_text(json.dumps(dict(id=tag,model=asdict(c),motion=asdict(p),code=src,engine=mj.__version__),indent=2))
    for j,(k,u)in enumerate(keys):
        d.ctrl[:]=control[j]
        mj.mj_step(a,d,nstep=n);q.append(d.qpos.copy());y=pose(c,d);v.append(y)
        if j+1==len(keys)or k!=keys[j+1][0]or j%12==0:
            z,wx=inspect(a,d,mnames)
            loads.append([j,*z])
            if z[-1]>peak:peak=z[-1];mp=wx
            if d.warning.number.any()or z[8]>6 or z[13]>25 or z[-1]>160 or max(z[:4])>15 or z[7]>4:
                print('abort',j,k,np.round(z,3),wx,flush=True);stop=k
        if j+1==len(keys)or k!=keys[j+1][0]or k==stop:
            print('%4d'%j,k,'q',np.round(y,4).tolist(),'load',np.round(z,3).tolist(),round(peak,2),mp,round(perf_counter()-t0,3),flush=True)
            peak=0.;mp=None;j0=j+1
            if k==stop:break
    with (s/'sample.npz').open('xb')as out:np.savez_compressed(out,u=control[:len(q)],q=q,final=d.qvel,v=v,loads=loads,phase=[k for k,_ in keys[:len(q)]])
if __name__=='__main__':run(sys.argv[1],*map(json.loads,sys.argv[2:]))
