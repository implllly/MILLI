"""Controlled sensitivity to radial clearance and residual approach error.
One motor stream per layout and bias. No feedback, fitting, learned policy or action replacement.
"""
from .guide import *
from .pocket import design,construct,Motion,program
from .baseline import native_hash,motor
from .accept import inspect,withdrawal
from .grade import decision
import json,time,sys,traceback
from concurrent.futures import ProcessPoolExecutor
FIXTURE=(36700,'fixture')
def plan(tag):
    base=ROOT/'allowance'/tag;base.mkdir(exist_ok=False,parents=True)
    grid=[(0,0)]+[(dx*gap,dy*gap)for gap in (40,80,140)for dx,dy in ((1,0),(-1,0),(0,1),(0,-1))]
    other=read(ROOT/'pilot/P25/study.json')
    trials=[]
    for slot,(seed,layout),precision in [('X',FIXTURE,'full'),('Y',(other['seed'],other['layout']),'full'),('Z',FIXTURE,'fine')]:
        for j,(dx,dy)in enumerate(grid):
            for v,a in ALLOW.items():
                k=slot+f'{j:02d}_{a:03d}'
                trials.append(dict(key=k,variant=v,radial_um=a,seed=seed,layout=layout,precision=precision,
                    bias_um=[dx,dy],order=j,slot=slot))
    assert len(trials)==195 and len({x['key']for x in trials})==195
    cfg=dict(trials=trials,version=source(),indices=grid,nominal=sha(ROOT/'pilot/P01/study.json'),variable=sha(ROOT/'pilot/P25/study.json'))
    save(base/'plan.json',cfg)
    return cfg
def source():
    return {**native_hash(),**{k:sha(k)for k in ('fastener/guide.py','fastener/bore_study.py','fastener/grade.py','fastener/accept.py',
          'fastener/pocket.py','precisionbench/clearance.py','fastener/capture.py','precisionbench/fasten.py')}}
@lru_cache(5)
def cell(variant):
    m,d=compile_bore(variant)
    return m,d,Native(m),certify(m,standard(),ALLOW[variant])
@lru_cache(3)
def motions(seed,layout,dx,dy):
    return program(standard(),design(seed,layout),Motion(line=(dx*1.e-6,dy*1.e-6,0.)))
def evaluate(args):
    base,test=args;key=test['key'];dst=base/key
    try:
        ts=time.monotonic();dst.mkdir(exist_ok=False)
        m,d,w,tested=cell(test['variant'])
        seed,layout=test['seed'],test['layout']
        c=design(seed,layout,test['precision'])
        dt=c.step;block=round(.001/dt)
        u,events=motions(seed,layout,*test['bias_um'])
        near=next(b for n,a,b in events if n=='arrival')
        construct(c,(m,d));w.reset(d)
        x=state(d);rows=np.empty((len(u)*block,64));poses=[];ids=[];fault=''
        for j,v in enumerate(u,1):
            d.ctrl[:]=v;section=rows[(j-1)*block:j*block]
            w.measure(d,section)
            if section[:,36:48].max()>240.:fault='penetration'
            elif section[:,19].max()>0:fault='incident'
            elif section[:,62].max()>3.5:fault='speed_stop'
            if j%20==0 or j==near or j==len(u)or fault:
                poses.append(state(d));ids.append(j)
            if fault:break
        r=rows[:j*block];end=state(d)
        rate=w.summary()
        g=decision(r,dt,'half',rate,m.opt.iterations)
        dist=withdrawal(end)
        g['detail']['tcp_distance_mm']=dist
        g['checks']['withdrawn']=dist>=14.
        g['failed']=[k for k,b in g['checks'].items()if not b]
        g['passed']=not g['failed']
        assert near<j
        support=inspect(r,np.asarray(poses),np.asarray(ids),x,end,dt,np.asarray(c.plate))
        air=r[near*block-1]
        mask=(r[:,26]<.8)&(r[:,0]>=near*.001)&(r[:,1]>=-.06)
        entrance=np.flatnonzero(mask)
        approach=float(r[entrance[0],55])if len(entrance)else None
        # Aggregate over a contiguous time axis so early contact cannot silently disappear.
        guide=r[:,34]*(r[:,0]>=near*.001);span=round(.005/dt)
        mean=np.convolve(guide,np.ones(span)/span,mode='valid')
        path=dst/'state.npz'
        np.savez_compressed(path,x=x,end=end,t=ids,q=poses,u=u)
        result=dict(test=test,cell=tested,commands=motor(u),reset=motor(x),start=motor(np.asarray([poses[ids.index(near)]])),
           near=near,handoff_mm=float(air[55]),approach_mm=approach,stop_depth_mm=float(r[-1,1]),
           end_tip_mm=float(r[-1,55]),end_tilt_deg=float(r[-1,7]),impact_N=float(guide.max()),
           impact5_N=float(mean.max()),guide_mNs=float(guide.sum()*dt*1000.),guide_overlap_um=float(r[:,43].max()),
           strict=bool(not fault and g['passed']),fault=fault,steps=j,planned=len(u),ticks=len(r),dt=dt,
           rate=rate,grading=g,impulse=support,trace=sha(path),raw=motor(r),elapsed=time.monotonic()-ts)
        save(dst/'summary.json',result)
        print('tested',key,j,result['strict'],fault,g['failed'][:3],round(result['stop_depth_mm'],4),round(result['impact5_N'],4),
             round(result['elapsed'],2),flush=True)
        return True
    except Exception:
        print('FAIL',key,traceback.format_exc(),flush=True);return False
def launch(tag,workers,arguments):
    base=ROOT/'allowance'/tag
    g=read(base/'plan.json')if base.exists()else plan(tag)
    assert g['version']==source()
    jobs=[(base,x)for x in g['trials']if not arguments or any(x['key'].startswith(k)for k in arguments)]
    keep=[]
    for path,t in jobs:
        f=base/t['key']/'summary.json'
        if not f.exists():keep.append((path,t))
        else:assert read(f)['test']==t
    print('starting',len(keep),'of',len(jobs),sha(base/'plan.json'),flush=True)
    with ProcessPoolExecutor(workers)as pool:ok=list(pool.map(evaluate,keep))
    assert all(ok);print('complete',len(jobs),flush=True)
if __name__=='__main__':launch(sys.argv[1],int(sys.argv[2]),sys.argv[3:])
