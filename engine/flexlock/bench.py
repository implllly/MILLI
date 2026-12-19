"""Interface for the arm-driven FFC fixture. All runtime observations use the onboard camera poses."""
from .acone import *
from .drive import Policy,path,raw_input,concise,sha,Observer
from .suite import parts,TRIALS
from .audit import grade,runlong
from .staging import rest
from scipy.ndimage import minimum_filter1d
from typing import NamedTuple
from dataclasses import replace
ID='electronics.ffc.flip_lock/v1'
TOOLS='FFC 29x41 side tweezers and a 32x62 forked shoe'
CAM_TAG='AC-FH12-01'
DEFAULT=dict(X=352.,Y=-2.5,angle=-95.,root=-20.)
TEXT={
    'zh':'夹住排线的蓝色补强端，掀开电路板上的翻盖。让触点朝下，水平送到底，压下翻盖锁紧，轻拉复查后松手撤离。',
    'en':'Grasp the blue reinforced end. Lift the actuator on the board. Insert the cable fully, level and contacts down. Close the lock, pull gently to verify retention, release and withdraw.'}
def design(seed=0,layout='fixture',precision='full',variant='nominal'):
    if type(seed)!=int or seed<0:raise ValueError('seed')
    if layout not in ('fixture','jitter','pilot'):raise ValueError('layout')
    if precision not in ('screen','full','convergence'):raise ValueError('precision')
    if variant not in ('nominal','missing','wide','wrongface','thin','thick','stiff','soft','fine','yaw'):raise ValueError('fixture variant')
    dt={'screen':20.,'full':10.,'convergence':5.}[precision]
    c=Design(**parts(variant,dt)[0])
    if layout=='pilot':return c
    a=replace(c,**DEFAULT)
    if layout=='fixture':return a
    z=np.random.default_rng(np.random.SeedSequence([seed,248,1771]))
    return replace(a,X=a.X+z.uniform(-3.4,3.4),Y=a.Y+z.uniform(-2.,1.4),
                   angle=a.angle+z.uniform(-1.6,1.05),root=a.root+z.uniform(-2.2,1.48))
class Survey(Cell):
    def reset(self):
        mj.mj_resetData(self.m,self.d)
        v=rest(self.c)
        self.setpair(v[:3],v[3],v[4:])
def blend(name,a,b,duration,dt):
    count=round(duration/dt)
    for j in range(count):
        t=(j+1)/count;f=t**3*(10.-15.*t+6.*t*t)
        yield name,(1.-f)*a+f*b,f
def motions(c,p,survey=True):
    g=rest(c);l,h,r=c.start();at=np.r_[l,h,r];end=None
    if survey:
        yield from blend('survey',g,g,.06,p.lag)
        yield from blend('preposition',g,at,.566,p.lag)
        yield from blend('quiet',at,at,.155,p.lag)
    for name,u,phase in path(c,p):
        if name=='terminal'and survey:break
        yield name,u,phase;end=u
    if survey:
        yield from blend('depart',end,g,.601,p.lag)
        yield from blend('terminal',g,g,.178,p.lag)
def release_tests(w,r):
    """Separate the measurable physical proof from independent seating and pin checks."""
    x=w.s;c=x.c;dt=x.m.opt.timestep;v=grade(w,r,x.R,c.at)
    mm=(r[:,1:4]*1.e3-c.at)@x.R
    angle=np.degrees(r[:,8]);load=r[:,22:24].min(1);grip=load>.005
    h0=c.table+c.thickness/2
    carry=(mm[:,2]>h0+.64)&(mm[:,0]<-3.)&grip
    first=np.flatnonzero(carry)
    outside=np.flatnonzero(mm[:,0]<=.1)
    start=int(outside[-1]) if len(outside) else 0
    placing=np.flatnonzero((mm[:,0]>c.travel-.09)&(angle>=75.)&grip&(np.arange(len(r))>start))
    contact=(angle<3.)&(angle>-3.)&(r[:,20]>.005)&(r[:,32:44].min(1)>.005)
    pull=grip&(-r[:,24]>=.20)
    verified=pull&contact&(np.abs(mm[:,0]-c.travel)<.09)
    mult=1.e3*dt
    # Require the actual force to persist, never a single transient. The scripted phase names are not consulted.
    last=int(np.ceil(.020/dt-1.e-7))
    cs=np.r_[0,np.cumsum(verified)];ids=np.flatnonzero(cs[last:]-cs[:-last]==last)
    t0=int(first[0])if len(first)else 0
    t1=int(placing[0])+1 if len(placing)else len(r)
    candidate=ids[ids>=t1]
    t2=int(candidate[0])+last if len(candidate)else len(r)
    stop=max(t0+1,t1);proof=max(t0+1,t2)
    miss=int((~grip[t0:proof]).sum())
    v.update(carry_ms=float(carry.sum()*mult),transport_gap_ms=(~grip[t0:stop]).sum().item()*mult,
        time_to_proof_s=t2*dt if len(candidate)else None,gap_until_proof_ms=miss*mult,uninterrupted_load_ms=runlong(verified)*mult,
        measured_pull_ms=runlong(pull)*mult,smallest_hold_N=load[t0:proof].min().item(),jaw_peak_N=load.max().item(),
        max_lift_mm=(mm[:,2].max()-h0).item(),peak_paddle_N=r[:,19].max().item())
    more=dict(pickup=len(first)>0 and len(placing)>0 and t0<t1,
              carry=len(first)>0 and len(placing)>0 and t0<t1 and v['carry_ms']>=.12*1000. and v['transport_gap_ms']==0.,
              continuity=len(candidate)>0 and miss==0,
              loaded_proof=len(candidate)>0,
              paddle=r[angle<75.,19].max(initial=0.)>.005 and v['peak_paddle_N']<3.,
              no_tool_overload=r[:,22:24].max()<8.)
    v['checks'].update({k:bool(a)for k,a in more.items()})
    v['diagnostics']={k:v['checks'].pop(k) for k in ('carry','continuity','level')}
    v['passed']=all(v['checks'].values())
    v['failed']=[k for k,b in v['checks'].items()if not b]
    return v
class Watch(Observer):
    width=52
    def __init__(self,s):
        self.s=s;super().__init__(s.m,s.c,s.R[:,0],('pad0','pad1'))
    def interval(self,raw):self.advance(self.s.d,raw)
def run(id,precision='full',layout='fixture',seed=0,variant='nominal',override=None):
    seed=int(seed);c=design(seed,layout,precision,variant);survey=layout!='pilot'
    policy=Policy(**dict(parts('nominal')[1],**(override or {})))
    s=(Survey if survey else Cell)(c);d=s.d;m=s.m
    t=time.perf_counter();w=Watch(s)
    cmds=list(motions(c,policy,survey))
    u=np.array([raw_input(c,v) for k,v,z in cmds])
    assert np.all((u>=m.actuator_ctrlrange[:,0])&(u<=m.actuator_ctrlrange[:,1]))
    assert id.isalnum()
    out=OUT/id;out.mkdir(parents=True,exist_ok=False)
    config=dict(id=id,precision=precision,layout=layout,seed=seed,variant=variant,design=asdict(c),script=asdict(policy),
                engine=mj.__version__,method='scripted',dt=m.opt.timestep,xml=__import__('hashlib').sha256(s.xml.encode()).hexdigest(),
                code={f:sha(f)for f in ['flexlock/'+k for k in ['acone.py','drive.py','bench.py','staging.py','audit.py','watch.c','suite.py','fixture.py']]})
    (out/'config.json').write_text(json.dumps(config,indent=2))
    n=round(policy.lag/m.opt.timestep);assert abs(n*m.opt.timestep-policy.lag)<1.e-12
    q=np.empty((len(u),m.nq));raw=np.zeros((len(u)*n,w.width));stages=[];names=[];last=0
    print(id,layout,u.shape,m.ngeom,n,flush=True)
    for j,(k,v,z)in enumerate(cmds):
        d.ctrl[:]=u[j];w.interval(raw[n*j:n*(j+1)]);names.append(k);q[j]=d.qpos
        if j+1==len(u)or cmds[j+1][0]!=k:
            end=n*(j+1)
            stages.append([k,last,end]);concise(k,raw[last:end],s.pose(),s.tools());last=end
    with (out/'trace.npz').open('xb')as f:np.savez_compressed(f,commands=u,dwell=n,qpos=q,last=d.qvel,phases=names)
    v=release_tests(w,raw)
    print('metrics',v['passed'],v['failed'],v['contacts'],v['depth_mm'],v['uninterrupted_load_ms'],v['gap_until_proof_ms'],v['obstruction_pair'],v['tool_pair'],flush=True)
    with (out/'witness.npz').open('xb')as f:np.savez_compressed(f,raw=raw)
    v.update(config=sha(out/'config.json'),trace=sha(out/'trace.npz'),witness=sha(out/'witness.npz'),
        stages=stages,wall_s=time.perf_counter()-t)
    (out/'metrics.json').write_text(json.dumps(v,indent=2))
if __name__=='__main__':run(*sys.argv[1:])
