"""Joint-space execution of a geometry-informed M.2 assembly. The wrist poses are converted to joint targets."""
from .routing import *
from dataclasses import asdict,replace
from .gauge import inspect
from .grade import measures,Watch
import hashlib

def selected(tag,**settings):
    series,k=tag.split('.')
    if not series.isalnum():raise ValueError(series)
    f=OUT.parent/'layout'/(series+'.jsonl')
    c,_=json.loads(f.read_text().splitlines()[int(k)])
    c.update(settings);c['source']=tuple(c['source'])
    return Rig(**c)
@dataclass(frozen=True)
class Policy(Motion):
    dt:float=.001
    pace:float=1.6
    tight:float=15.7
    advance:float=0.
    elevation:float=0.
    lag:float=0.
    rate:float=.0
    ahead:float=.0
    wedge:float=0.
    extra:float=0.
    pause:float=.0
    stage:bool=True
    preclose:float=22.38
    seal:float=21.82
    soft:float=.128
    recover:float=.127
    mass:float=.0
    smooth:float=.007
    onset:float=22.
    end:float=3.0
    drift:float=0.
    approach_y:float=0.
    slow_entry:float=1.
    settle_end:float=0.
def script(c,p):
    prev=None
    def smooth(z):
        v=np.clip(z,0.,1.)
        return v*v*(3.-2.*v)
    seq=list(scheduled(c,p))
    from itertools import groupby
    for k,batch in groupby(seq,lambda a:a[0]):
      data=list(batch)
      if k=='entry'and p.slow_entry!=1.:
        from .gauge import lead
        goal=lead(p,p.angle);origin=goal-6.45*axis(p.angle)
        n=round(p.slow_entry*len(data))
        def entry(i):
           u=data[-1][1].copy()
           t=i/n;f=t**3*(10.-15.*t+6.*t*t)
           u[:3]=origin*(1.-f)+goal*f
           return k,u
        data=[entry(i+1)for i in range(n)]
      for i,(_,u)in enumerate(data):
        t=(i+1)/len(data)
        if k in ('cross','aim','entry','pause','fold','seat'):
            adj=smooth(t) if k=='cross'else 1.
            adj*=1.-smooth(t)if k=='seat'else 1.
            u[1]+=p.approach_y*adj
        if k in ('fold','seat','dwell'):
            if k=='fold':w=smooth((p.onset-u[3])/(p.onset-p.end))
            elif k=='seat':w=1.
            else:w=1.-smooth(t)
            u[0]+=p.advance*w
            u[1]+=p.drift*w
            u[2]+=p.settle_end*w
        if p.stage and k=='grip':
            if prev!='grip':
                now=u.copy();now[4]=28.
                for key,goal,dur in [('level',28.,p.recover),('near',p.preclose,.112),('bite',p.seal,p.soft),('grip',p.tight,.114)]:
                    n=round(p.pace*dur/p.dt);start=now[4]
                    for j in range(n):
                        t=(j+1)/n;now[4]=start+(goal-start)*t**3*(10.-15.*t+6.*t*t)
                        yield key,now.copy()
            prev=k
            continue
        prev=k
        if k in ('seat','dwell','approach_cam','approach_down','lower','turn','wait','off','retract','cam_off','leave_cam','release'):u[2]+=p.elevation
        yield k,u
def planner(x,p):
    c=x.c;d=x.d;prev=None;out=[];markers=[];phases=[]
    for j,(k,u)in enumerate(script(c,p)):
        try:q=x.control(u,prev)
        except Exception as ex:raise ValueError(('ik',j,k,u.tolist(),str(ex)))
        if prev is not None and np.abs(q-prev).max()>.05:raise ValueError(('branch',j,k))
        out.append(q);markers.append(u);prev=q;phases.append(k)
    base=np.array(out)
    assert np.max(abs(base[0]-d.ctrl))<1.e-6
    pair=base.copy()
    if p.mass:
        from .dynamics import inertial
        pair=inertial(x,base,p)
    elif p.lag:
        speed=np.gradient(base,p.dt,axis=0)
        ratio=-x.m.actuator_biasprm[:,2]/x.m.actuator_gainprm[:,0]
        ratio[[6,7,14,15]]=0.
        pair+=p.lag*speed*ratio
    return pair,np.array(markers),np.array(phases),base
def rawsummary(x,raw):
    v=x.pose()
    z=np.array([raw[:,10:14].min(),raw[:,10:14].max(),raw[:,14].max(),raw[:,16].max(),raw[:,17].max(),
        raw[:,18].max(),raw[:,19].max(),raw[:,20].max(),raw[:,22].max(),raw[:,25].max(),raw[:,28].max()])
    return '%s %d %s'%(np.round(v,4).tolist(),sum(raw[-1,36:103]>.01),np.round(z,4).tolist())
def run(id,layout,d=None,options=None,stop=None):
    assert id.isalnum()
    c=selected(layout,**(d or {}));p=Policy(**(options or {}));t0=perf_counter()
    x=Pair(c);m=x.m;w=Watch(m,c,True);d=x.d;n=round(p.dt/m.opt.timestep)
    assert abs(n*m.opt.timestep-p.dt)<1.e-11
    u,targets,kinds,refs=planner(x,p)
    if np.any(u<m.actuator_ctrlrange[:,0])or np.any(u>m.actuator_ctrlrange[:,1]):raise ValueError('ctrl clipping')
    assert np.all(np.isfinite(u))
    out=OUT/id;out.mkdir(parents=True,exist_ok=False)
    src=dict(id=id,layout=layout,design=asdict(c),motion=asdict(p),method='scripted',dt=m.opt.timestep,engine=mj.__version__,stop=stop,
           xml=hashlib.sha256(x.xml.encode()).hexdigest(),observer=sha(w.lib),
           code={f:sha(f)for f in ['edgekey/'+k for k in ['drive.py','gauge.py','robots.py','routing.py','form.py','geometry.py','grade.py','dynamics.py','watch.c','ceil.py']]})
    (out/'config.json').write_text(json.dumps(src,indent=2))
    raw=np.empty((len(u)*n,w.width));steps=[];q=np.empty((len(u),m.nq));start=0;fault=None
    speed=np.abs(np.diff(u,axis=0)/p.dt).max(0)
    print(id,layout,m.ngeom,n,len(u),speed.round(4).tolist(),perf_counter()-t0,flush=True)
    for j,k in enumerate(kinds):
        d.ctrl[:]=u[j]
        seg=raw[j*n:(j+1)*n];w.advance(d,seg)
        q[j]=d.qpos
        if seg[:,[15,17,18,19,22]].max()>10. or seg[:,25].max()>80. or seg[:,10:14].max()>15.:
            top=seg[seg[:,25].argmax()]
            fault=('limit',int(j),[x.names[int(m)]for m in top[26:28]])
        if fault or j+1==len(u) or kinds[j+1]!=k:
            rr=raw[start*n:(j+1)*n];steps.append([str(k),start*n,(j+1)*n]);start=j+1
            print('%5d'%j,k,rawsummary(x,rr),'tool',np.round(x.tools()-targets[j],3).tolist(),round(perf_counter()-t0,2),flush=True)
            if k==stop or fault:break
    nend=j+1;raw=raw[:nend*n];q=q[:nend]
    v=measures(w,raw)
    print('score',id,v['passed'],v['failed'],v['contacts'],v['first_pitch_deg'],v['tail_error_mm'],v['wrong_pair'],fault,flush=True)
    with (out/'trace.npz').open('xb')as f:
        np.savez_compressed(f,commands=u[:nend],qpos=q,dwell=n,last=d.qvel,phases=kinds[:nend],targets=targets[:nend])
    with (out/'witness.npz').open('xb')as f:np.savez_compressed(f,raw=raw)
    v.update(config=sha(out/'config.json'),trace=sha(out/'trace.npz'),witness=sha(out/'witness.npz'),
         stages=steps,peak_command_rate=speed.tolist(),fault=fault,finished=nend==len(u),wall=perf_counter()-t0)
    with (out/'metrics.json').open('x')as f:json.dump(v,f,indent=2,allow_nan=False)
if __name__=='__main__':run(sys.argv[1],sys.argv[2],*map(json.loads,sys.argv[3:]))
