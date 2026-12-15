"""Dual AC-One scripted development sequence. Only articulated arm joint targets enter physics."""
from .acone import *
from .audit import Observer,grade,sha
from typing import Optional
@dataclass(frozen=True)
class Policy:
    lag:float=.001
    lever:float=74.
    down:float=-10.5
    press:float=.032
    proof:float=.059
    place:float=.906
    seat:float=.746
    air:float=2.08
    pick:float=.0
    on:float=.60
    approach:float=.22
    squeeze:float=.142
    open:float=.27
    shut:float=.364
    align:float=.187
    feed:float=.395
    shift:float=0.
    tilt:float=0.
    y:float=0.
    lift_x:float=0.
    lift_z:float=0.
    close_x:float=0.
    close_z:float=0.
    close_early:float=0.
    pull_s:float=.125
    seam:float=0.
    optional:str=''
def path(c,p):
    l,g,r=c.start();u=np.r_[l,g,r];z0=c.table+c.thickness*.5
    def leg(label,length,L=None,G=None,R=None,point=None):
        start=u.copy();target=np.r_[L if L is not None else start[:3],G if G is not None else start[3],R if R is not None else start[4:]]
        t=round(length/p.lag)
        for j in range(1,t+1):
            t0=j/t;s=t0**3*(10.-15.*t0+6.*t0*t0)
            u[:]=(1.-s)*start+s*target
            if point:u[4:]=point(s)
            yield label,u.copy(),s
    yield from leg('ready',.055)
    yield from leg('low',p.approach,[c.root,0.,z0+p.pick],9.,[-1.862,0.,.545])
    yield from leg('level',.053)
    yield from leg('clamp',p.squeeze,G=c.pad_gap,R=[-.57,0.,.58])
    yield from leg('settle',.043)
    def up(s):return orbit(-4.54+(p.lever+4.54)*s,[-2.57,0.,-.559])+[p.lift_x,0,p.lift_z]
    if p.optional!='shut':
        yield from leg('open',p.open,point=up)
        yield from leg('confirm',.054)
    yield from leg('take',.184,[c.root,0.,p.air],R=[-1.76,0.,5.57])
    yield from leg('carry',.37,[-1.25,p.y,p.air],R=[3.54,0.,5.6])
    yield from leg('align',p.align,[-1.25,p.y,p.place])
    yield from leg('dwell',.044)
    x=c.travel+p.press-p.shift
    yield from leg('insert',p.feed,[x,p.y,p.place+p.tilt])
    yield from leg('contact',.047)
    if p.optional!='open':
        def down(s):
            return orbit(c.lift+3.3+(p.down-c.lift-3.3)*s,[-2.49,0.,.843])+[p.close_x,0,p.close_z]
        yield from leg('behind',.159,R=down(0.))
        yield from leg('close',p.shut,[x,p.y,p.place-p.close_early],point=down)
        yield from leg('lock',.097,[x,p.y,p.seat])
        yield from leg('clear',.197,R=[-1.84,0.,5.34])
    yield from leg('unload',.051,[x-p.press,p.y,p.seat])
    yield from leg('tug',p.pull_s,[x-p.press-p.proof,p.y,p.seat])
    yield from leg('check',.070)
    yield from leg('restore',.076,[x-p.press,p.y,p.seat])
    yield from leg('release',.132,G=10.57)
    yield from leg('withdraw',.229,[x-p.press,p.y,12.],R=[2.3,0.,17.6])
    yield from leg('terminal',.118)
def raw_input(c,cmd):
    return np.r_[c.left(cmd[:3],cmd[3]),c.right(cmd[4:])]
def concise(key,v,pose,tools):
    xyz,R=pose;tip,gap,blade=tools;angles=Rotation.from_matrix(R).as_euler('xyz',degrees=True)
    pos=np.round(np.r_[xyz,angles],4)
    top=np.round(np.max(v[:,[11,16,19,26,29,30,44]],0),3)
    print('%9s'%key,'p',pos,'ang',round(np.degrees(v[-1,8]),2),'j',v[-1,22:24].round(3),'pins',np.sum(v[-1,32:44]>.005),'minFx',round(min(v[:,24]),3),'peak',top,'tools',np.r_[tip,gap,blade[0],blade[2]].round(3),flush=True)
def run(id,cfg={},controls={},stop=None,source=None):
    c=Design(**cfg);p=Policy(**controls);t0=time.perf_counter()
    s=Cell(c);d=s.d;m=s.m;dt=m.opt.timestep;w=Observer(m,c,c.R[:,0],('pad0','pad1'))
    n=round(p.lag/dt);assert abs(p.lag-n*dt)<1.e-10
    motions=list(path(c,p))
    u=np.array([raw_input(c,v) for key,v,h in motions])
    assert np.all((u>=m.actuator_ctrlrange[:,0])&(u<=m.actuator_ctrlrange[:,1]))
    v=np.zeros((n*len(u),52));qs=np.empty((len(u),m.nq));names=[];last=0
    lastq=None;seg=[];resume=0
    assert id.isalnum();out=OUT/id;out.mkdir(parents=True,exist_ok=False)
    files=['flexlock/'+k for k in ('acone.py','fixture.py','audit.py','drive.py','watch.c')]+['decisions/FFC248.md']
    config=dict(design=cfg,policy=controls,method='scripted',model=asdict(c),script=asdict(p),id=id,engine=mj.__version__,
               code={k:sha(k)for k in files},dt=dt,partial=stop,origin=source)
    (out/'config.json').write_text(json.dumps(config,indent=2))
    print('loaded',m.ngeom,m.nq,len(u),n,time.perf_counter()-t0,flush=True)
    for j,(key,target,f) in enumerate(motions):
        d.ctrl[:]=u[j];names.append(key);w.advance(d,v[j*n:(j+1)*n])
        qs[j]=d.qpos
        if j+1==len(motions)or motions[j+1][0]!=key:
            phase=v[last:(j+1)*n];concise(key,phase,s.pose(),s.tools())
            seg.append([key,last,(j+1)*n]);last=(j+1)*n
            if stop==key:break
    k=j+1;v=v[:k*n];qs=qs[:k];u=u[:k]
    with (out/'trace.npz').open('xb')as file:
        np.savez_compressed(file,commands=u,qpos=qs,last=d.qvel,dwell=n,phases=names)
    result=grade(w,v,s.R,c.at)
    short={k:result[k]for k in ('passed','failed','loaded_ms','peak_um','pair','tool_pair','obstruction_pair','crowns_um','bend_deg','twist_deg','max_feed_mm','guide_N')}
    print('grade',short,round(time.perf_counter()-t0,3),flush=True)
    with (out/'witness.npz').open('xb')as file:np.savez_compressed(file,raw=v)
    result.update(config=sha(out/'config.json'),trace=sha(out/'trace.npz'),witness=sha(out/'witness.npz'),stages=seg,wall_s=time.perf_counter()-t0)
    (out/'metrics.json').write_text(json.dumps(result,indent=2))
if __name__=='__main__':run(sys.argv[1],*map(json.loads,sys.argv[2:]))
