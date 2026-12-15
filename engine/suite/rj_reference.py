"""Explicitly privileged fixture planner for bound and failure cases. The runner sees only a fixed tape.
Generates public 50 Hz commands from fixture dimensions, without modifying contacts or the scoring rules.
"""
from precisionbench import Harness,ProtocolSpec,make,replay
from precisionbench.ethernet import nominal,TASK,rot,Rot
from precisionbench.fixture_test import Tape
from ethernet.seeds import hand
from ethernet.press import smooth
from .regression import read,sha,save,ROOT
from dataclasses import asdict,dataclass
from pathlib import Path
from time import perf_counter
import numpy as np,sys,json

@dataclass(frozen=True)
class Recipe:
    peak:float=13.50
    h:float=0.
    y:float=0.
    gap:float=0.
    pace:float=1.
    close_ms:int=180
    travel_ms:int=860
    release_ms:int=480
    clear:float=0.
    depth:float=0.
    raise_by:float=0.
    tilt:float=0.
    edge:float=0.
    h0:float=0.
    y0:float=0.
    high:float=0.
    pause:int=100

def script(e,p,seed,start):
    c=e.c
    arm=e.a.r
    port=c.target();R=c.H
    feed=R.T@(c.start()-port)
    off,a=hand(seed)
    tip=feed+np.array([0.,0.,24.])
    att=np.zeros(3);gap=26.
    base=e.a.m.body_pos[1]
    # Same frame convention as RJ45._tool(). No tip or port sensor enters a policy observation.
    origin=rot(-c.beta)@rot(yaw=180*int(c.flip))@arm.fixed
    def command(x,theta,g):
        t=Rot.from_rotvec(theta,degrees=True).as_matrix()
        pos=1.e-3*(port+R@(x+t@c.offset()))-base
        quat=Rot.from_matrix(R@t@origin@arm.fixed.T@np.diag([1.,-1.,-1.])).as_quat()
        return np.r_[pos,quat,g*.001]
    events=[];out=[]
    def move(name,ms,x=None,g=None,a=None):
        nonlocal tip,att,gap
        x0,old,g0=tip,att,gap
        if x is not None:tip=np.asarray(x)
        if a is not None:att=np.asarray(a)
        if g is not None:gap=g
        n=max(1,round(ms/20.));first=len(out)
        for j in range(n):
            t=smooth((j+1)/n)
            out.append(command(x0+t*(tip-x0),old+t*(att-old),g0+t*(gap-g0)))
        events.append([name,first,len(out)])
    if start=='feed':
        pick=feed+np.array([p.depth,0.,p.raise_by])
        move('settle',100);move('approach',380,pick)
        move('rest',80);move('preclose',300,g=10.65);move('pinch',80,g=10.2)
        move('grip',p.close_ms,g=p.gap);move('load',80)
        move('free',160,pick+[0.,0.,5.]);move('lift',500,pick+[0.,0.,54.])
        move('raised',100)
        if p.high:move('guard',600,off+[-p.high,0.,14.],a=a)
        move('carry',p.travel_ms,off,a=a);move('handoff',140)
    else:
        tip=off;att=a;gap=0.
    move('align',260,[-3.,p.y0,p.h0],a=[0.,p.tilt,0.])
    move('entry',240*p.pace,[1.75,p.y,p.h])
    move('engage',340*p.pace,[9.,p.y,p.h])
    move('seat',260*p.pace,[p.peak,p.y,p.h+p.edge])
    move('hold',p.pause)
    if p.clear:move('ease',180,tip+[-p.clear,0.,0.])
    move('release',p.release_ms,g=24.)
    move('open',80)
    move('retreat',480,tip+[-35.,0.,25.])
    move('rest',220)
    return np.asarray(out),events

def run(tag,arm,seed,start='feed',precision='full',layout='fixture',params=None):
    p=Recipe(**(params or {}))
    dest=ROOT/'rj'/tag
    dest.mkdir(exist_ok=False,parents=True)
    init=perf_counter()
    cfg=dict(arm=arm,precision=precision,layout=layout)
    kw=dict(observation='proprio',command='pose_base',cameras=(),start=start,hz=50,maximum_chunk=24)
    temp=make(TASK,ProtocolSpec(horizon=1,**kw),**cfg)
    temp.c=nominal(arm,precision,layout,seed)
    try:actions,events=script(temp,p,seed,start)
    finally:temp.close()
    e=make(TASK,ProtocolSpec(horizon=len(actions),**kw),**cfg)
    save(dest/'plan.json',dict(tag=tag,seed=seed,params=asdict(p),config=e.specification(),events=events,version=sha(__file__)))
    path=dest/'public.npz'
    with Harness(e,Tape(actions))as h:
        z=h.run(seed,save=path)
        s=e.s;r=s.meter.signal();end=z['metrics']
        q=np.stack([v[2]for v in s.seq]);dq=np.stack([v[3]for v in s.seq])
        np.savez_compressed(dest/'witness.npz',raw=r,t=np.array([x[0]for x in s.seq]),q=q,dq=dq,
            ctrl=np.stack([v[4]for v in s.seq]),pose=np.stack([v[8] for v in s.seq]))
        live=(r[:,1]>=0.)&(r[:,1]<11.65)
        bad=live&(r[:,15:17].min(1)<=.01)
        index=np.flatnonzero(bad)
        brief=dict(name=tag,steps=z['steps'],arm=arm,seed=seed,strict=end['strict'],retained=end['inserted_and_retained'],
           failure=[k for k,v in end.get('detail',{}).get('checks',{}).items()if not v],fault=end['fault'],
           peak=float(r[:,1].max()),end=r[-1,1:5].tolist(),missed=int(bad.sum()),msec=float(bad.sum()*s.m.opt.timestep*1000),
           above=int(live.sum()),maxpen=float(r[:,21].max()),grip=float(r[live,15:17].min())if live.any()else 0.,
           near=float(r[:,19].max()),sampled_speed=abs(dq[:,:s.r.n+2]).max(0).tolist(),
           released=end.get('detail',{}).get('airgap_mm'),elapsed=perf_counter()-init,sha=sha(path))
        save(dest/'summary.json',brief)
        print('rj',tag,arm,z['steps'],end['strict'],brief['failure'],end['fault'],np.round(r[-1,1:5],4),
             round(brief['peak'],4),brief['missed'],round(brief['maxpen'],2),round(brief['elapsed'],1),flush=True)
def verify(tag):
    dest=ROOT/'rj'/tag;path=dest/'public.npz'
    assert read(dest/'summary.json')['sha']==sha(path)
    v=replay(path)
    assert v['physics']and v['observations']
    save(dest/'replay.json',v)
    print('verified',tag,v,flush=True)
if __name__=='__main__':
    if sys.argv[1]=='check':
        for item in sys.argv[2:]:verify(item)
    else:
        key,arm,seed,start,res,layout,*kw=sys.argv[1:]
        run(key,arm,int(seed),start,res,layout,json.loads(kw[0])if kw else None)
