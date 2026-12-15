"""Scripted joint commands on the articulated platform. No joint or object overrides."""
from .robot import *
from scipy.ndimage import gaussian_filter1d
from .form import OUT as ROOT
STORE=ROOT/'runs'
@dataclass(frozen=True)
class Script(Motion):
    pace:float=1.21
    smooth:float=.008
    mass:float=1.
    lag:float=1.
    load:float=1.
    proof:float=.154
    pry:float=-.125
    proof_x:float=.144
    push:float=0.
    horizontal:float=0.
    pull:float=0.
    offset:float=16.
    bearing:float=.0
    proof_offset:float=0.
    shear:float=0.
    down:float=.0
    t_start:float=.22
    t_end:float=.92
    nudge:float=.0
def ramp(x):
    x=np.clip(x,0.,1.)
    return x*x*(3.-2.*x)
def law(c,p,u,stages):
    """Equivalent loads in the placement frame to compensate by joint commands."""
    data=np.zeros((len(u),4,3))
    for k in np.unique(stages):
        ids=np.flatnonzero(stages==k)
        t=np.arange(1,len(ids)+1)/len(ids)
        if k in ('settle','pick','narrow','grip','free','retreat','verify'):continue
        support=ramp((t-.17)/.7)if k=='bite'else ramp(1.-t/.53)if k=='release'else 1.
        data[ids,0,2]=support*p.load*c.mass*9.81
        if k=='snap':
            rise=ramp((t-p.t_start)/.4)
            window=rise*(1.-ramp((t-p.t_end)/.08))
            data[ids,1,2]=-window*p.push
            data[ids,1,0]=window*p.horizontal
            data[ids,3,2]=-rise*p.down
        if k in ('dwell','pull','check','relax','release'):
            factor=ramp((t-.1)/.76) if k=='pull' else ramp((.9-t)/.76) if k=='relax' else 1. if k=='check'else 0.
            data[ids,2,2]=p.pull*factor
            data[ids,2,0]=p.shear*factor
            data[ids,3,2]=-support*p.down*(1.-factor)
    return data
def sequence(c,p):
    prev=c.park
    def slide(k,to,secs):
        nonlocal prev
        n=round(secs*p.pace/p.dt)
        for j in range(1,n+1):
            t=j/n;s=t**3*(10.-15.*t+6.*t**2)
            yield k,(1.-s)*prev+s*to
        prev=to
    yield from slide('view',c.park,.064)
    yield from slide('arrive',c.start+[0,0,36.,0.,3.],.75)
    yield from slide('descend',c.start,.291)
    for k,u in plan(c,p):
        prev=u
        if k=='verify' and p.release:break
        yield k,u
    if p.release:
        yield from slide('leave',c.park,.76)
        yield from slide('verify',c.park,.194)
def solve_path(x,p,blocks):
    prev=None;poses=[];labels=[];refs=[]
    for k,u in blocks:
        q=x.control(u,prev)
        if prev is not None and abs(q-prev).max()>.05:raise ValueError(('IK jump',k,q-prev))
        prev=q;poses.append(u);refs.append(q);labels.append(k)
    return np.array(refs),np.array(poses),np.array(labels)
def compensate(x,p,refs,u,labels):
    m=x.m;c=x.c;d=mj.MjData(m);J=np.empty((3,m.nv))
    block=slice(x.a,x.a+6)
    targets=inertial(x,refs,p)
    kp=m.actuator_gainprm[:,0]
    work=law(c,p,u,labels)
    anchors=np.array([[1.45,0.,34.9],[p.offset,0.,-.12],[p.proof_offset,0.,-.95],[-16.,0.,0.]])
    body=m.site_bodyid[m.site(x.tip).id].item()
    for i,(q,v) in enumerate(zip(refs,u)):
        if not work[i].any():continue
        d.qpos[:16]=q
        mj.mj_kinematics(m,d);mj.mj_comPos(m,d)
        Q=angle(v[3])
        for j,g in enumerate(work[i]):
            if not g.any():continue
            a=c.world(v[:3]+Q@anchors[j])*.001
            mj.mj_jac(m,d,J,None,a,body)
            targets[i,block]+=J[:,block].T@(c.R@g)/kp[block]
    if np.any(targets<m.actuator_ctrlrange[:,0])or np.any(targets>m.actuator_ctrlrange[:,1]):raise ValueError('servo limits')
    return targets
def cutoff(z):
    for key,group,cap in (('collision',[22],14.),('rail',[37],36.),('pad',[10,11,12,13],12.),('overlap',[25],110.)):
        if any(z[:,j].max()>cap for j in group):return key+'_limit'
    return ''
def run(name,design,settings=None,detail=0,stop='',panel=Panel):
    assert name.isalnum()
    c=Design(**design);p=Script(**(settings or {}))
    t0=perf_counter();x=panel(c);m=x.m;d=x.d;w=Watch(m,c,True)
    n=round(p.dt/m.opt.timestep)
    if d.ncon:raise ValueError(('initial',x.obstacles()))
    assert abs(n*m.opt.timestep-p.dt)<1.e-10
    path=STORE/name;path.mkdir(parents=True,exist_ok=False)
    refs,u,labels=solve_path(x,p,sequence(c,p))
    targets=compensate(x,p,refs,u,labels)
    code=['form','geometry','gauge','robot','drive']
    src=dict(name=name,design=asdict(c),script=asdict(p),engine=mj.__version__,type='scripted',planned=len(targets),
        xml=textsha(x.xml),observer=sha(w.lib),source={k:sha(k)for k in [*['railmount/'+a+'.py'for a in code],
         'railmount/watch.c','edgekey/dynamics.py','precisionbench/servo.py','usbbay/station.py']},stop=stop)
    if panel is not Panel:
        src['profile']=panel.revision
        src['source'].update({k:sha(k)for k in panel.assets})
    (path/'config.json').write_text(json.dumps(src,indent=2))
    print('setup',name,m.nq,m.ngeom,m.nmesh,len(targets),n,round(perf_counter()-t0,2),x.tool(),flush=True)
    raw=np.zeros((len(targets)*n,w.width));qpos=np.zeros((len(targets),m.nq));tools=np.zeros((len(targets),5))
    s=0
    for j,(k,a) in enumerate(zip(labels,targets)):
        d.ctrl[:]=a
        seg=raw[j*n:(j+1)*n];w.advance(d,seg)
        qpos[j]=d.qpos;tools[j]=x.tool()
        fault=cutoff(seg)
        if fault or j+1==len(labels)or labels[j+1]!=k or (detail and j%detail==0 and k in ('thread','hang','snap','pull','relax')):
            print(j,report(w,d,raw[s*n:(j+1)*n],k,perf_counter()-t0),np.round(tools[j]-u[j],4),fault,flush=True)
            s=j+1
            if fault or k==stop:break
    end=j+1
    with (path/'trace.npz').open('xb')as f:
        np.savez_compressed(f,qpos=qpos[:end],last=d.qvel,commands=targets[:end],marks=u[:end],frames=tools[:end],phases=labels[:end],dwell=n)
    with (path/'witness.npz').open('xb')as f:np.savez_compressed(f,raw=raw[:end*n])
    z=dict(finished=len(targets)==end,fault=fault,steps=end,ticks=end*n,wall=perf_counter()-t0,
           trace=sha(path/'trace.npz'),witness=sha(path/'witness.npz'),config=sha(path/'config.json'))
    with (path/'summary.json').open('x')as f:json.dump(z,f,indent=2)
    print('saved',name,z['finished'],fault,z['ticks'],round(z['wall'],1),flush=True)
if __name__=='__main__':run(sys.argv[1],*parse(sys.argv[2:]))
