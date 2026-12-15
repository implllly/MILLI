"""Free-start M3 from feed. Prepared trajectories are privileged development references and optional handoff prefixes only."""
from .sensing import *
from free228 import Hand,DEPOT,LEG
from dataclasses import dataclass,replace,asdict
@dataclass(frozen=True)
class Setup:
    plate:tuple=(.41830858,-.09342531,.04)
    feed:tuple=(.40189198,-.02014582,.04)
    stock:tuple=(0.,0.,0.)
    hover:tuple=(-.0017,.00135,.0042)
    pad:float=1.0035247166042585
    step:float=.000125
def design(seed,layout,precision='full'):
    dt={'full':.000125,'fine':.0000625,'coarse':.00025}.get(precision)
    if not dt or layout not in ('fixture','jitter','variable'):raise ValueError('M3 fresh start configuration')
    a=Setup(step=dt)
    v=np.random.default_rng([seed,83477]).uniform(-1.,1.,12)
    phi=np.pi*v[0];r=.0008+(v[1]+1.)*.00165
    a=replace(a,hover=(float(r*np.cos(phi)),float(r*np.sin(phi)),.00395+.00135*v[2]))
    if layout!='fixture':
        a=replace(a,plate=tuple(np.array(a.plate)+[.005*v[3],.004*v[4],.0]),
                    feed=tuple(np.array(a.feed)+[.005*v[5],.004*v[6],.0]))
    if layout=='variable':
        a=replace(a,stock=(v[7]*.00011,v[8]*.00012,v[9]*.021),pad=.98+v[10]*.105)
    return a
def construct(c,compiled=None):
    m,d=model(0)if compiled is None else compiled
    m.opt.timestep=c.step
    mj.mj_resetData(m,d)
    m.body('fixture').pos[:]=c.plate;m.body('feed').pos[:]=c.feed
    arm=Hand(m)
    m.geom_friction[arm.pad_ids,0]=c.pad
    d.qpos[8:11]=np.array(c.feed)+[*c.stock[:2],.002235]
    d.qpos[11:15]=[np.cos(c.stock[2]*.5),0.,0.,np.sin(c.stock[2]*.5)]
    d.qpos[15:18]=DEPOT+[.0,.0,.00008];d.qpos[18:22]=[1.,0.,0.,0.]
    arm.reset(d,np.array(c.feed)+[0.,0.,.0242],.016)
    assert not d.ncon and not d.time and not d.qvel.any() and not d.qfrc_applied.any()
    return m,d
@dataclass(frozen=True)
class Motion:
    pick:tuple=(.0,.0,.000055)
    line:tuple=(.0,.0,.0)
    width:float=.00480
    depth:float=.0058
    correction:bool=False
    moving:bool=False
    stop:str='clear'
    release:float=.29
    speed:float=1.
    lag:float=.0
def moves(c,p):
    source=np.array(c.feed)+[.0,.0,.0022]
    target=np.array(c.plate)+[.0,.0,.0142]
    take=source+p.pick
    carry=target+c.hover
    line=target+p.line
    aim=take+[.0,.0,.028]
    if p.correction:
        take=take+[c.stock[0],c.stock[1],.0];aim=take+[.0,.0,.028]
    x=source+[.0,.0,.022];w=.016
    def phase(k,n,q=None,g=None):
        nonlocal x,w
        last=x;gap=w
        if q is not None:x=q
        if g is not None:w=g
        a=np.arange(1,n+1)[:,None]/n
        f=a*a*a*(10.+a*(-15.+6.*a))
        return k,np.c_[last+f*(x-last),gap+f*(w-gap)]
    yield phase('settle',128)
    yield phase('approach',468,take)
    yield phase('wait',130)
    yield phase('pinch',286,g=p.width)
    yield phase('held',95)
    yield phase('lift',568,aim)
    yield phase('raised',70)
    if p.stop=='raised':return
    yield phase('transfer',775,np.r_[carry[:2],aim[2]])
    yield phase('lower',370,carry)
    yield phase('arrival',133)
    if p.stop=='arrival':return
    yield phase('align',360,np.r_[line[:2],target[2]+.002])
    yield phase('guide',round(640/p.speed),line-[0.,0.,.0049])
    yield phase('insert',round(248/p.speed),line-[0.,0.,p.depth])
    yield phase('pause',174)
    if p.stop=='hold':return
    yield phase('release',round(1000*p.release),g=.016)
    yield phase('after',65)
    yield phase('back',626,line+[0.,0.,.037])
    yield phase('clear',376)
def program(m,c,p):
    arm=Hand(m);parts=[];stages=[];i=0
    for tag,vals in moves(c,p):
        stages.append((tag,i,i+len(vals)));i+=len(vals)
        parts.append(np.stack([arm.pose(q[:3],q[3])for q in vals]))
    u=np.concatenate(parts)
    if p.lag:
        from precision.arm import KV,KP
        u[:,:6]+=p.lag*np.diff(u[:,:6],axis=0,prepend=u[:1,:6])*(np.asarray(KV[:6])/np.asarray(KP[:6]))/.001
    assert (u>=m.actuator_ctrlrange[:,0]).all()and (u<=m.actuator_ctrlrange[:,1]).all()
    return u,stages
def assess(c,r):
    dt=c.step;n=round(.2/dt);t=r[-n:]
    return dict(depth_mm=float(t[-1,1]),tip_error_mm=float(t[-1,55]),tilt=float(max(t[:,7])),
           delta_um=float(np.ptp(t[:,1])*1e3),seat_N=float(t[:,48].mean()),support_ms=float(dt*1000*(t[:,48]>.001).sum()),
           speed=float(max(r[:,62])),effort=float(max(r[:,63])),
           held_s=float((r[:,23:25].min(1)>.05).sum()*dt),highest_mm=float(-r[:,1].min()),
           incident=int(r[:,19].sum()),pen_um=r[:,36:48].max(0).tolist(),iterations=int(r[:,18].max()))
def verify_handoff(c,r):
    t=r[-round(.080/c.step):]
    if t[:,23:25].min()<.05 or t[:,25].max()>.001:return 'grasp'
    if (t[:,1]>-.65).any()or t[:,26].max()>5. or t[:,7].max()>2.:return 'approach'
    if r[:,19].max()or r[:,62].max()>1. or r[:,63].max()>1.+1.e-9:return 'actuation'
    return ''
def run(seed,layout='fixture',p=Motion(),precision='full',tag='test'):
    from time import perf_counter
    t=perf_counter();c=design(seed,layout,precision)
    m,d=construct(c);w=Native(m);w.reset(d);u,s=program(m,c,p)
    frames=[];h=round(.001/c.step)
    v=np.empty((len(u)*h,64));init=state(d)
    print('setup',seed,tag,asdict(c),flush=True)
    for k,a,b in s:
        for i in range(a,b):
            d.ctrl[:]=u[i];w.measure(d,v[i*h:i*h+h])
            if i%10==9 or i==b-1:frames.append(np.r_[i+1,state(d)])
        r=v[a*h:b*h];z=r[-1]
        print('stage',k,b,*(round(x,5)for x in [*z[[1,7,23,24,25,26,55]],max(r[:,62]),max(r[:,19]),r[:,36:48].max(),perf_counter()-t]),flush=True)
        if k=='arrival':print('prefix',verify_handoff(c,v[:b*h]),flush=True)
        if max(r[:,19])>0 or r[:,36:48].max()>240.:break
    root=ROOT/'pilot'/tag;root.mkdir(exist_ok=False,parents=True)
    a=assess(c,v[:b*h])
    np.savez_compressed(root/'pilot.npz',raw=v[:b*h],u=u[:b],q=frames,start=init,end=state(d))
    save(root/'study.json',dict(seed=seed,layout=layout,precision=precision,setup=asdict(c),plan=asdict(p),
          events=s,sample=a,steps=b,physics=w.summary(),file=sha(root/'pilot.npz')))
    print('result',tag,a,flush=True)
