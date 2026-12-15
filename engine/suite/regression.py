"""API and observability audit across the published tasks. A passing test here is not a manipulation success."""
from precisionbench import ProtocolSpec,Harness,replay,Invoke,make
from precisionbench.catalog import BY_NAME,SITES,hold,check
from precisionbench.core import fingerprint,hash_array
from precisionbench.bimanual import ALLOWED,dual_packet,dual_contract
from precisionbench.adapters import describe,packet
import numpy as np,json,sys,hashlib,traceback,time
from pathlib import Path
from dataclasses import replace,asdict
from concurrent.futures import ProcessPoolExecutor
ROOT=Path('experiments/suite')
def save(p,y):
    with p.open('x')as f:json.dump(y,f,allow_nan=False,indent=2,ensure_ascii=False)
def read(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def denied(fn,k=ValueError):
    try:fn()
    except k:return
    raise AssertionError('invalid request accepted')
def no_writes(o):
    if isinstance(o,dict):
        for v in o.values():no_writes(v)
    if isinstance(o,np.ndarray):
        assert not o.flags.writeable and np.isfinite(o).all()
def rights(o,p):
    no_writes(o)
    if p.observation=='rgb':
        assert set(o)=={'instruction','time_s','exposure_s','images'}
    elif p.observation=='state':
        assert set(o)-ALLOWED and 'images'not in o
    else:
        assert not set(o)-ALLOWED and {'q','dq','target_gripper','target_q','gripper','tcp'}<=set(o)
    if p.has_rgb:
        assert set(o['images'])==set(p.cameras)
        for a in o['images'].values():assert a.dtype==np.uint8 and a.shape[-1]==3 and a.std()>5.
        assert 0<=o['exposure_s'][0]<=o['time_s'][0]
    else:assert not {'exposure_s','images'}&set(o)
def denied_views(site,task,arm):
    opts=site.options(task,arm)
    p=ProtocolSpec(cameras=('inspection_orbit',),start=site.role(task))
    denied(lambda:make(task,p,**opts))
    # Explicitly reject requesting privileged port-frame actions under visual observations.
    denied(lambda:replace(p,cameras=('head',),command='policy_local').validate())
def one_control(path,task,k,seed,kind='joint',profile='proprio',arm='ac'):
    site=BY_NAME[task];p=site.role(task)
    e=site.open(profile,kind,steps=3,rate=50,name=task,arm=arm,language='en'if profile=='state'else 'zh')
    t0=time.monotonic()
    try:
        assert e.specification()['task']==task
        o,info=e.reset(seed=seed);rights(o,e.protocol)
        assert not info and o['time_s'][0]==0. and e.observation_space.contains(o)
        denied(e.report,RuntimeError)
        first=fingerprint(o);a=hold(o,kind)
        assert e.action_space.contains(a),(a,e.action_space)
        for z in [a[:-1],np.full_like(a,np.nan),np.r_[a[:-1],-.005],np.full_like(a,128.)]:
            denied(lambda:e.step(z))
        if kind=='pose_base':
            z=a.copy();z[3:7]=0.;denied(lambda:e.step(z))
        log=[]
        for j in range(3):
            a=hold(o,kind)
            if j==1 and kind.startswith('delta'):a[0]=.00008
            if j==1 and kind=='joint':a[0]+=.00001
            z,r,d,t,info=e.step(a);rights(z,e.protocol)
            if j==0:assert fingerprint(o)==first
            assert not info and r==0. and (d,t)==(False,j==2)and abs(z['time_s'][0]-(j+1)*.02)<1.e-8,(r,d,t,info,task)
            log.append(fingerprint(z));o=z
        denied(lambda:e.step(a),RuntimeError)
        y=e.report()
        assert not y['strict'] and not y.get('fault'),y.get('fault')
        post=fingerprint(y)
        assert fingerprint(e.reset(seed=seed)[0])==first
        rec=dict(task=task,arm=arm,profile=profile,kind=kind,n=k,seed=seed,site=site.index,
            dims=list(a.shape),t0=first,chain=log,strict=y['strict'],ticks=y.get('ticks'),v=y['v'],end=post,
            keys=sorted(o),duration=time.monotonic()-t0)
        save(path/'check.json',rec)
        return rec
    finally:e.close()
def job(x):
    path,task,k,arm,profile,kind,seed=x
    key=f'{k:02d}-{arm}-{profile}-{kind}';folder=path/key
    try:
        folder.mkdir(exist_ok=False)
        if kind=='joint'and profile=='proprio':denied_views(BY_NAME[task],task,arm)
        z=one_control(folder,task,k,seed,kind,profile,arm)
        print('ok',key,task,z['ticks'],round(z['duration'],2),flush=True)
        return True
    except Exception:
        print('FAIL',key,task,traceback.format_exc(),flush=True)
        return False
def controls(tag,n,accept=None):
    check();root=ROOT/tag;root.mkdir(exist_ok=False)
    tasks=[]
    for k,task in enumerate(BY_NAME,1):
        seed=3770100+k
        for arm in (('ac','piper','l5','panda')if BY_NAME[task].index==1 else ('ac',)):
            for profile,cmd in [('proprio',a)for a in ('joint','delta_tool','delta_base','pose_base')]+[('state','joint')]:
                tasks.append((root,task,k,arm,profile,cmd,seed))
    if accept:tasks=[v for v in tasks if v[2]in accept]
    save(root/'plan.json',dict(version=sha(__file__),catalog=sha('precisionbench/catalog.py'),cases=[v[1:]for v in tasks]))
    with ProcessPoolExecutor(n)as pool:passed=list(pool.map(job,tasks))
    print('total',len(passed),sum(passed),flush=True)
    if not all(passed):raise RuntimeError('see individual failures')
if __name__=='__main__':controls(sys.argv[1],int(sys.argv[2]),list(map(int,sys.argv[3:])))
