"""Evaluation with an explicit roster and sealed episodes. This is an in-process interface for trusted code.
Never provide a seed, case identifier, perturbation or fixture transform to a policy factory.
"""
from collections import Counter,defaultdict
from dataclasses import asdict,dataclass
from pathlib import Path
import csv,hashlib,importlib,inspect,json,math
import numpy as np
from . import Harness,replay
from .arena import VERSION,schedule
from .catalog import BY_NAME,hold
from .core import fingerprint,hash_array

def require(condition,reason):
    if not condition:raise ValueError(reason)
def digest(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as f:
        for v in iter(lambda:f.read(1<<20),b''):h.update(v)
    return h.hexdigest()
def read(f):
    return json.loads(Path(f).read_text(encoding='utf8'))
def save(f,x):
    s=json.dumps(x,indent=2,allow_nan=False,ensure_ascii=False)
    with Path(f).open('x',encoding='utf8')as stream:stream.write(s+'\n')
def records(path,rows):
    require(bool(rows),'no records requested')
    with Path(path).open('x',encoding='utf-8-sig',newline='')as f:
        w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
def seconds(c):
    return {'mechanical.m3.drive/v1':120,'mechanical.m3.undo/v1':120,'mechanical.m3.cycle/v1':225}.get(c.task,15)

@dataclass(frozen=True)
class Track:
    observation:str='rgb_proprio'
    command:str='joint'
    hz:int=20
    width:int=320
    stride:int=1
    samples:int=4
    language:str='zh'
    maximum_chunk:int=12
    render_threads:int=1
    probe:int=0
    hand:str='auto'
    def kwargs(self,c):
        config=asdict(self)
        ticks=config.pop('probe')
        require(type(ticks)is int and 0<=ticks<=seconds(c)*self.hz,'invalid probe length')
        require(self.command in ('joint','pose_base','delta_base','delta_tool'),'unsupported command')
        return dict(config,horizon=ticks or seconds(c)*self.hz)

@dataclass(frozen=True)
class Interface:
    task:str
    arm:str
    start:str
    hz:int
    horizon:int
    profile:str
    cameras:tuple
    action:str
    chunk:int
    low:tuple
    high:tuple
    calibration:object=None
    control_hand:str='single'

def describe(e,c):
    from robot_views import control_hand, wrist_for, check_mounts
    p=e.protocol
    hand=control_hand(e)
    check_mounts(e, c.station)
    cal=None
    if p.observation=='rgb_proprio':
        if hand=='both':
            from .bimanual import dual_contract
            cal=dual_contract(e)
        else:
            from .adapters import describe as contract
            cal=contract(e,wrist_for(e))
    return Interface(c.task,c.arm,p.start,p.hz,p.horizon,p.observation,tuple(p.cameras),p.command,p.maximum_chunk,
       tuple(e.action_space.low.tolist()),tuple(e.action_space.high.tolist()),cal,hand)
def stationary(port):
    require(port.profile!='rgb','stationary demo requires proprioception')
    return lambda observation:hold(observation,port.action)
def routed(port):
    from . import Invoke
    still=stationary(port)
    return (lambda observation:Invoke('wait','Hold the current command',1)),{'wait':still}
def factory(ref):
    if ref in ('hold','route'):return {'hold':stationary,'route':routed}[ref]
    mod,sep,name=ref.partition(':')
    require(sep and all(v.isidentifier()for v in [*mod.split('.'),name]),'expected module:function')
    result=getattr(importlib.import_module(mod),name)
    require(callable(result),'a factory must be callable')
    return result
def select(split=None,arm=None,station=None,primary=False,task=None,ids=None):
    cases=schedule()
    if ids:
        require(len(set(ids))==len(ids),'repeated case')
        require(not any((station,arm,split,primary,task)),'case list conflicts with filter')
        return [cases[k]for k in ids]
    out=[c for c in cases.values()if (not split or c.split==split)and(not station or c.station==station)
       and (not arm or c.arm==arm)and (not primary or c.task==BY_NAME[c.task].primary)and(not task or c.task==task)]
    require(bool(out),'empty selection')
    return out
def line(c):
    return dict(**asdict(c),primary=c.task==BY_NAME[c.task].primary,seconds=seconds(c))
def manifest(cases,track,agent,label,fn):
    require(label and len(label)<=200,'supply a method label')
    start=[line(c)for c in cases]
    require(len({c.key for c in cases})==len(cases)>0,'invalid roster')
    return dict(version=VERSION,plan=asdict(track),agent=agent,method=label,driver_sha=digest(inspect.getfile(fn)),
                episode_count=len(cases),roster=start,roster_sha=fingerprint(start))
def execute(folder,cases,track,agent,label):
    folder=Path(folder);fn=factory(agent)
    plan=manifest(cases,track,agent,label,fn);folder.mkdir(parents=True,exist_ok=False)
    save(folder/'plan.json',plan)
    for c in cases:
        file=folder/(c.key+'.npz')
        e=c.open(**track.kwargs(c))
        try:
            system=fn(describe(e,c))
            policy,skills=system if isinstance(system,tuple)else(system,None)
            h=Harness(e,policy,skills)
            report=h.run(c.seed,save=file)
        finally:e.close()
        save(folder/(c.key+'.json'),dict(version=VERSION,key=c.key,file=digest(file),
                    plan=digest(folder/'plan.json'),report=fingerprint(report)))
        print(c.key,report['steps'],'strict',report['metrics']['strict'],report['metrics'].get('fault',''),flush=True)
    return plan

def check_events(events,hashes,r,p):
    require(isinstance(events,list)and r['queries']==len(events)>0,'invalid query count')
    tick=0
    for v in events:
        require(v['tick']==tick and tick<r['steps'] and v['hash']==hashes[tick],'bad event chain')
        n=v['planned'];require(type(n)is int and 1<=n<=p.maximum_chunk,'chunk length')
        require(math.isfinite(v['ms'])and v['ms']>=0.,'negative latency')
        req=v['request']
        if req:
            require(req['name']==v['policy']and req['execute']==n and 0<len(req['instruction'])<=768,'routing')
        else:require(v['policy']=='direct','missing route')
        tick+=n
    require(tick>=r['steps'],'truncated log')
    times=[x['ms']for x in events]
    require(float(np.median(times))==r['policy_ms_median']and float(np.percentile(times,95))==r['policy_ms_p95'],'query timing')
def audit(folder,c,track,plan_hash):
    """Rebuild the original configuration before invoking independent fresh simulation."""
    file=folder/(c.key+'.npz')
    seal=read(folder/(c.key+'.json'))
    require(seal['version']==VERSION and seal['key']==c.key and seal['plan']==plan_hash and digest(file)==seal['file'],'seal mismatch')
    with np.load(file,allow_pickle=False)as z:
        require(set(z.files)=={'report','events','actions','rewards','observations'},'bad tape')
        r=json.loads(str(z['report']));hashes=z['observations'];events=json.loads(str(z['events']))
        a=z['actions'];rew=z['rewards']
    require(r['seed']==c.seed and fingerprint(r)==seal['report'],'unmatched episode')
    e=c.open(**track.kwargs(c))
    try:
        p=e.protocol
        require(fingerprint(e.specification())==fingerprint(r['config']),'wrong configuration')
        n=r['steps'];require(type(n)is int and 1<=n<=p.horizon,'duration')
        require(a.shape==(n,*e.action_space.shape)and a.dtype==np.float64 and np.isfinite(a).all(),'invalid action array')
        require((a>=e.action_space.low).all()and (a<=e.action_space.high).all(),'action bounds')
        require(hash_array(a)==r['action_sha256']and rew.shape==(n,)and np.isfinite(rew).all(),'bad action digest')
        require(hashes.shape==(n+1,)and fingerprint(tuple(map(str,hashes)))==r['observation_chain'],'bad observation chain')
        check_events(events,hashes,r,p)
    finally:e.close()
    proof=replay(file)
    require(proof==dict(steps=n,physics=True,observations=True),'incomplete replay')
    m=r['metrics'];strict=m['strict']
    require(type(strict)is bool,'not a strict flag')
    return dict(strict=strict,ticks=n,early=n<p.horizon,fault=m.get('fault')or'',
            retained=m.get('inserted_and_retained'),action_sha=r['action_sha256'],
            sensor_sha=r['observation_chain'],calls=r['queries'],p95=r['policy_ms_p95'],episode_sha=seal['file'])
def index(folder):
    plan=read(folder/'plan.json')
    require(plan['version']==VERSION,'version mismatch')
    rows=plan['roster']
    require(0<len(rows)==plan['episode_count']and fingerprint(rows)==plan['roster_sha'],'inconsistent roster')
    chosen=select(ids=[r['key']for r in rows])
    require(rows==[line(c)for c in chosen],'not a published case')
    require(len(plan['driver_sha'])==64 and plan['method']and plan['agent'],'missing method')
    track=Track(**plan['plan'])
    return plan,chosen,track
def summarize(cases,results,track):
    buckets=defaultdict(list);pairs=defaultdict(list)
    registry=schedule()
    for c in cases:
        t=(c.station,c.task,c.arm,c.start,c.split)
        buckets[t].append(c.key)
        if c.paired:pairs[t].append(c)
    groups=[]
    for (i,t,arm,start,split),keys in buckets.items():
        verified=[results[k]for k in keys if results[k]['status']=='verified']
        sizes=sum((a.task,a.arm,a.start,a.split)==(t,arm,start,split)for a in registry.values())
        w=sum(a['strict']for a in verified);full=len(verified)==sizes
        valid=bool(full and not track.probe)
        both=[(results[a.paired]['strict'],results[a.key]['strict'])for a in pairs[i,t,arm,start,split]
              if results[a.key]['status']=='verified'and results.get(a.paired,{}).get('status')=='verified']
        groups.append(dict(station=i,task=t,primary=BY_NAME[t].primary==t,arm=arm,start=start,split=split,
           available=sizes,requested=len(keys),verified=len(verified),missing=sum(results[k]['status']=='missing'for k in keys),
           invalid=sum(results[k]['status']=='invalid'for k in keys),stopped_early=sum(x['early']for x in verified),
           fault_count=sum(bool(x['fault'])for x in verified),strict_count=w,
           mechanically_retained=sum(bool(x['retained'])for x in verified)if i==1 else None,
           comparable=valid,strict_fraction=w/sizes if valid else None,matched_pairs=len(both),
           pass_to_fail=sum(a and not b for a,b in both),fail_to_pass=sum(b and not a for a,b in both)))
    return groups
def grade(path,output):
    folder=Path(path);out=Path(output);out.mkdir(parents=True,exist_ok=False)
    plan,cases,track=index(folder);h=digest(folder/'plan.json')
    keys={c.key for c in cases}
    extra=sorted(f.name for f in folder.iterdir()if f.suffix in ('.npz','.json')and f.name!='plan.json'and f.stem not in keys)
    results={}
    for c in cases:
        result=dict(**line(c),status='missing',error='',strict=None,ticks=None,early=None,fault=None,retained=None,
                    action_sha=None,sensor_sha=None,calls=None,p95=None,episode_sha=None)
        if (folder/(c.key+'.npz')).exists()or(folder/(c.key+'.json')).exists():
            try:result.update(**audit(folder,c,track,h),status='verified')
            except Exception as err:
                result.update(status='invalid',error=f'{type(err).__name__} {str(err)[:400]}')
        print(c.key,result['status'],result['error'],flush=True)
        results[c.key]=result
    groups=summarize(cases,results,track)
    complete=not extra and all(v['status']=='verified'for v in results.values())
    if extra:
        for g in groups:g.update(comparable=False,strict_fraction=None)
    info=dict(version=VERSION,plan_sha=h,label=plan['method'],agent=plan['agent'],driver=plan['driver_sha'],
         track=asdict(track),diagnostic=bool(track.probe),extra=extra,all_requested_verified=complete,
         counts=dict(Counter(x['status']for x in results.values())),groups=groups)
    records(out/'episodes.csv',list(results.values()))
    records(out/'groups.csv',groups);save(out/'summary.json',info)
    return info
