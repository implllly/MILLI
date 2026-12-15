"""Record a scheduled trial. Controls, material states and witness rows are stored; scoring is a separate pass."""
from runtime_paths import native_name
from .path import *
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
import zipfile
def files():
    names=['datumplate/'+n for n in ('layout.py','cell.py','meter.py','monitor.cpp','shape.py','path.py','record.py','build.sh')]
    names+=['opticalseat/reach.py','springwire/layout.py','usbbay/bimanual.py','usbbay/station.py',
            'edgekey/form.py','edgekey/dynamics.py','precisionbench/servo.py','pistongland/arm.py','pistongland/model.py','spindlering/drive.py',
            'metrology/acone.h','metrology/acone.py',str(ac.URDF),str(OUT/native_name('monitor'))]
    from usbbay.station import DATA
    names.append(str((DATA/'dual.xml').relative_to(Path.cwd())))
    return {j:sha(j)for j in names}
def read(path):return Path(path).read_text()
def fetch(path):return json.loads(read(path))
def norm(a):return json.loads(json.dumps(a,allow_nan=False))
def save(path,obj):
    with Path(path).open('x')as f:json.dump(obj,f,allow_nan=False,indent=2)
def signatures():
    return dict(engine=mj.__version__,source=files())
def schedule(label,rows,driver,dependencies=None):
    assert label in 'CDEFGHJKLMNPQRSTUVWXYZ' and len(rows)<=98 and len(label)==1
    for i,item in enumerate(rows):
        assert item['key']==f'{label}{i+1:02d}' and not (STORE/item['key']).exists()
        Nest(**item['design']).check()
        Recipe(**item['recipe'])
    p=OUT/('grid'+label+'.json')
    save(p,dict(name=label,**signatures(),driver=str(driver),builder=sha(driver),runs=rows,dependencies=dependencies or{}))
    print('scheduled',label,len(rows),sha(p),flush=True)
def spec(label,partial=False):
    p=OUT/('grid'+label+'.json');data=fetch(p)
    assert data['name']==label and data['source']==files()and data['engine']==mj.__version__
    assert sha(data['driver'])==data['builder']
    if not partial:assert all(sha(k)==v for k,v in data['dependencies'].items())
    return data
def command(item,x):
    if item.get('matched'):
        code=item['matched']
        p=STORE/code;ref=fetch(p/'summary.json')
        assert sha(p/'trace.npz')==ref['trace']and ref['finished']
        with np.load(p/'trace.npz')as f:
            commands,targets,phases=f['commands'],f['targets'],f['phases']
        assert digest(commands.data)==ref['control']and commands.shape[1]==16
        # Match the reset configuration to the source reset. The first compensated
        # command includes the gravitational torque of the passive gauge plunger.
        source=fetch(p/'config.json')
        assert ref['config']==sha(p/'config.json')and source['ordered']==ref['control']
        initial=np.asarray(source['reset_ctrl'])
        np.testing.assert_allclose(x.d.ctrl,initial,rtol=0.,atol=1.e-12)
        home=np.repeat(initial[None,:],65,axis=0)
        expected=inertial(x,home,Recipe(**source['trial']['recipe']))[0]
        np.testing.assert_allclose(commands[0],expected,rtol=0.,atol=1.e-12)
        return commands,targets,phases
    return tape(x,Recipe(**item['recipe']))
def run(key):
    start=perf_counter();grid=spec(key[0],True);item=grid['runs'][int(key[1:])-1];assert item['key']==key
    c=Nest(**item['design']);x=Rig(c);w=Monitor(x);d=x.d;m=x.m
    u,y,names=command(item,x);h=round(.001/c.dt);n=len(u)
    assert n<=22000 and np.all(u[:,[6,14]]==u[:,[7,15]])and np.isfinite(u).all()
    lo,hi=x.m.actuator_ctrlrange.T;assert np.all((u>=lo)&(u<=hi))
    p=STORE/key;p.mkdir(exist_ok=False,parents=True)
    cfg=dict(key=key,trial=item,**signatures(),table=sha(OUT/('grid'+key[0]+'.json')),
          model=digest(x.xml.encode()),reset_ctrl=d.ctrl.tolist(),ordered=digest(u.data),dwell=h,planned=n,
          compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu,m.ncam])
    save(p/'config.json',cfg)
    q=np.empty((n,m.nq));v=np.empty((n,m.nv));z=np.empty((h*n,w.width))
    t=perf_counter()
    with Path('logs/dp_case_'+key).open('x')as f:
        print('start',n,c.spacing_error,c.step,round(t-start,2),file=f,flush=True)
        for i,cmd in enumerate(u):
            r=z[i*h:i*h+h];d.ctrl[:]=cmd;w.advance(d,r);q[i]=d.qpos;v[i]=d.qvel
            fault=stop(r)
            if fault or i+1==n or i%500==499:
                print(i+1,names[i],round(perf_counter()-t,2),stat(x,r),fault,file=f,flush=True)
                if fault:break
    solve=perf_counter()-t;k=i+1;z=z[:k*h];q=q[:k];v=v[:k]
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()and w.rates[0]==len(z)
    typ=mj.mjtState.mjSTATE_INTEGRATION;last=np.empty(mj.mj_stateSize(m,typ))
    mj.mj_getState(m,d,last,typ)
    np.savez_compressed(p/'trace.npz',qpos=q,qvel=v,commands=u[:k],targets=y[:k],phases=names[:k],last=last,dwell=h)
    save_observer(p/'witness.npz',z)
    assert cfg['source']==files() and cfg['engine']==mj.__version__
    out=dict(key=key,steps=k,ticks=k*h,fault=fault,finished=k==n,elapsed=d.time,solve=solve,wall=perf_counter()-start,
             config=sha(p/'config.json'),trace=sha(p/'trace.npz'),witness=sha(p/'witness.npz'),raw=digest(z.data),actuation=w.summary(),
             control=digest(u[:k].data),states=digest(q.data),v_sha=digest(v.data),peak=z.max(0).tolist(),minimum=z.min(0).tolist())
    save(p/'summary.json',out)
    print('recorded',key,k,fault,round(out['actuation']['speed_ratio'],3),round(z[:,52].max()*1.e6,4),round(solve,2),flush=True)
def dispatch(jobs,keys):
    assert len(set(keys))==len(keys)and all(not(STORE/k).exists()for k in keys)
    with ProcessPoolExecutor(int(jobs))as pool:list(pool.map(run,keys))
if __name__=='__main__':dispatch(sys.argv[1],sys.argv[2:])
