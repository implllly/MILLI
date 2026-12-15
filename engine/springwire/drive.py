from .path import *
from time import perf_counter
STORE=OUT/'runs'
def run(name,design,script,stop='',inspect=0):
    assert name.isalnum()
    c=Cell(**design);p=Script(**script);t0=perf_counter()
    x=Unit(c);m=x.m;d=x.d;w=Watch(x);n=round(p.dt/m.opt.timestep)
    assert abs(n*m.opt.timestep-p.dt)<1.e-10
    q,u,k=solve_path(x,p,path(c,p));ctrl=targets(x,p,q,u)
    dst=STORE/name;dst.mkdir(parents=True,exist_ok=False)
    files=['springwire/'+f+'.py'for f in ('section','cell','trace','layout','path','armfit','drive')]+['springwire/sense.c','edgekey/dynamics.py','usbbay/station.py','precisionbench/servo.py']
    config=dict(name=name,design=asdict(c),script=asdict(p),type='scripted',planned=len(ctrl),xml=textsha(x.xml),
                observer=sha(w.lib),engine=mj.__version__,source={k:sha(k)for k in files},stop=stop)
    (dst/'config.json').write_text(json.dumps(config,indent=2))
    print('setup',name,n,len(ctrl),m.ngeom,m.nq,m.nv,round(perf_counter()-t0,3),flush=True)
    raw=np.empty((len(ctrl)*n,w.width));qpos=np.empty((len(ctrl),m.nq));a=0
    for j,(action,stage)in enumerate(zip(ctrl,k)):
        d.ctrl[:]=action
        r=raw[j*n:(j+1)*n]
        w.advance(d,r);qpos[j]=d.qpos;fault=cutoff(r)
        if fault or j+1==len(ctrl)or k[j+1]!=stage or(inspect and j%inspect==0):
            print(j,describe(w,d,raw[a*n:(j+1)*n],stage),fault,flush=True);a=j+1
            if fault or stop==stage:break
    t1=perf_counter();count=j+1
    np.savez_compressed(dst/'trace.npz',commands=ctrl[:count],qpos=qpos[:count],last=d.qvel,phases=k[:count],targets=u[:count],dwell=n)
    np.savez_compressed(dst/'witness.npz',raw=raw[:count*n])
    stats=dict(finished=count==len(ctrl),fault=fault,steps=count,ticks=count*n,wall=t1-t0,elapsed=round(d.time,9),
         trace=sha(dst/'trace.npz'),witness=sha(dst/'witness.npz'),config=sha(dst/'config.json'))
    (dst/'summary.json').write_text(json.dumps(stats,indent=2))
    print('done',name,stats['finished'],stats['fault'],count,count*n,round(t1-t0,3),flush=True)
if __name__=='__main__':run(sys.argv[1],**json.loads(sys.argv[2]))
