"""Joint-space tape generator and full integration records, separate from scoring."""
from .arm import *
from spindlering.drive import save_observer,read_observer
from edgekey.dynamics import inertial
STORE=OUT/'runs'
@dataclass(frozen=True)
class Route:
    dt:float=.001
    lag:float=1.
    mass:float=1.
    smooth:float=.008
    gap:float=-.037
    dx:float=0.
    dy:float=0.
    dz:float=0.
    approach:float=1.
    at:float=.221
    place_x:float=0.
    place_y:float=0.
    stop:str='full'
    close:float=.271
    feed:float=.652
    leave:float=.332
    hold:float=.083
    px:float=0.
    py:float=0.
    retract:bool=True
    touch:bool=True
    pick:bool=True
def moves(c,p):
    last=c.home.copy()
    def leg(k,time,to):
        nonlocal last
        n=round(time*1.e3)
        for i in range(n):
            u=(i+1)/n
            yield k,last+(to-last)*u**3*(10.+u*(6.*u-15.))
        last=to
    if p.pick:
        approach=Transfer(start=18.,open=23.,delta=p.gap,x=p.dx,y=p.dy,z=p.dz,above=c.roof,
               h=p.at,u=p.place_x,v=p.place_y,speed=p.approach,stop=p.stop=='held')
        for phase,u in plan(c,approach):
            last[:4]=u
            yield phase,last.copy()
            if p.stop=='lift'and phase=='carry':return
        if p.stop=='held':return
        v=c.home;v[2]=c.roof
        yield from leg('return_left',.648,v)
        yield from leg('park_left',.244,c.home)
    else:yield from leg('reset',.12,c.home)
    if p.stop=='transfer':return
    v=c.home;v[6]=c.roof
    yield from leg('wake',.168,v)
    to=v.copy();to[4:7]=[p.px,p.py,c.roof]
    yield from leg('above',.648,to)
    if p.touch:
        pilot=Program(start=c.roof,distance=p.close,feed=p.feed,leave=p.leave,seat=.284,initial=.053,stop=p.hold,retract=p.retract)
        for phase,z in Rig.profile(type('Profile',(),dict(c=c))(),pilot):
            last[6]=z
            if phase=='inspection':phase='rest_after'
            yield phase,last.copy()
        if not p.retract:return
    yield from leg('return_right',.674,v)
    yield from leg('park_right',.206,c.home)
    yield from leg('audit',.193,c.home)
def plan_arms(a,p):
    ref=[];goals=[];phase=[];last=None
    for name,u in moves(a.c,p):
        try:v=a.desired(u,last)
        except (ValueError,ArithmeticError)as e:raise ValueError((name,len(goals),u,e))from e
        if last is not None and np.max(np.abs(last-v))>.062:raise ValueError(('branch',name,len(goals)))
        ref.append(v);goals.append(u);phase.append(name);last=v
    q=np.stack(ref);u=inertial(a,q,p)
    lo,hi=a.m.actuator_ctrlrange.T
    assert np.all((u>=lo)&(u<=hi))and np.all(u[:,[6,14]]==u[:,[7,15]])
    return u,np.stack(goals),np.array(phase)
def stop(r):
    for j,b,k in [(79,1.,'impact'),(27,.00042,'depth'),(7,1.46,'extension'),(12,19.**2,'speed'),(32,.85,'self'),(92,48.,'pressure')]:
        if r[:,j].max()>b:return k
    if r[:,6].min()<.74:return 'fold'
    if r[:,18].min()<.0005:return 'floor'
    return ''
def sources():
    return {k:sha(k)for k in ['pistongland/'+f for f in ('model.py','compound.py','arm.py','material.cpp','rod.hpp','sleeve.py','cradle.py','cycle.py')]+
           ['edgekey/dynamics.py','springwire/layout.py','spindlering/drive.py','precisionbench/servo.py','usbbay/station.py',str(OUT/'material.so')]}
def digest(a):return hashlib.sha256(a).hexdigest()
def state(a,r):
    d=a.d;c=a.c
    left=c.local(.5*(d.site('shoe0').xpos+d.site('shoe1').xpos));face=c.local(d.site('face').xpos)
    pos=c.local(r[16:19])
    return ('L %.3f %.3f %.3f  R %.3f %.3f %.3f  O %.3f %.3f %.3f ang %.2f N %.3f %.3f %.3f %.3f %.3f  g %.3f..%.3f'%(
           *left,*face,*pos,np.degrees(np.arccos(np.clip(r[24],-1.,1.))),r[44],r[46],r[34],r[38],r[48],r[6],r[7]))
def run(key,seal=None,route=None,verbose=True):
    assert key.isalnum()
    t=perf_counter();c=Cell(**(seal or{}));p=Route(**(route or{}))
    a=Machine(c);m=a.m;d=a.d;w=a.meter;count=round(.001/c.dt)
    assert abs(c.dt*count-.001)<1.e-10
    commands,points,labels=plan_arms(a,p);n=len(commands);src=sources()
    cfg=dict(name=key,design=asdict(c),program=asdict(p),source=src,model=digest(a.xml.encode()),engine=mj.__version__,
                planned=n,dwell=count,compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu])
    dest=STORE/key;dest.mkdir(exist_ok=False,parents=True)
    (dest/'config.json').write_text(json.dumps(cfg,indent=2))
    raw=np.empty((n*count,w.width));q=np.empty((n,m.nq));v=np.empty((n,m.nv))
    print('start',key,n,count,round(perf_counter()-t,3),flush=True)
    t1=perf_counter();fault='';s=0
    for i,cmd in enumerate(commands):
        d.ctrl[:]=cmd;y=raw[i*count:(i+1)*count]
        w.advance(d,y);q[i]=d.qpos;v[i]=d.qvel
        fault=stop(y)
        if i==n-1 or fault or labels[i]!=labels[i+1]or i%500==499:
            recent=raw[s*count:(i+1)*count]
            if verbose:
                print(i,labels[i],int(perf_counter()-t1),state(a,y[-1]),'um %.3f'% (recent[:,27].max()*1.e6),
                    'stray %.3f'%recent[:,79].max(),fault,flush=True)
                if recent[:,79].max()>1.e-5:print([a.names[int(j)]for j in recent[recent[:,79].argmax(),81:83]],flush=True)
            s=i+1
            if fault:break
    end=perf_counter();n=i+1;raw=raw[:n*count]
    flag=mj.mjtState.mjSTATE_INTEGRATION;last=np.empty(mj.mj_stateSize(m,flag));mj.mj_getState(m,d,last,flag)
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()
    np.savez_compressed(dest/'trace.npz',commands=commands[:n],qpos=q[:n],qvel=v[:n],phases=labels[:n],targets=points[:n],last=last,dwell=count)
    save_observer(dest/'witness.npz',raw)
    assert src==sources()
    info=dict(finished=n==len(commands),steps=n,ticks=len(raw),elapsed=d.time,wall=end-t,solve=end-t1,
              trace=sha(dest/'trace.npz'),config=sha(dest/'config.json'),witness=sha(dest/'witness.npz'),
              raw=digest(raw.data),states=digest(q[:n].data),control=digest(commands[:n].data),fault=fault)
    (dest/'summary.json').write_text(json.dumps(info,indent=2))
    print('done',key,fault,n,n*count,round(end-t,2),flush=True)
if __name__=='__main__':run(sys.argv[1],**(json.loads(sys.argv[2])if len(sys.argv)>2 else{}))
