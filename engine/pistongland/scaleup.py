"""Repeat the same pickup attempts while changing only collision arc count. No optimiser."""
from .curved import *
from .batch import ProcessPoolExecutor
def cases():
    def item(seed=9252,layout='jitter',subarc=3,gap=-.037,variant='nominal',precision='full',kind='install',viewpoint=None,**args):
        return dict(seed=seed,layout=layout,subarc=subarc,variant=variant,precision=precision,kind=kind,
               viewpoint=viewpoint,route=dict(gap=gap,**args))
    # All four phases, including the first one which passed in the 40-section commissioning model.
    for choice in (3,5):
        for angle in ('same','mirror','quarter','half'):
            yield dict(item(subarc=choice,gap=.96,kind='lift',stop='lift'),angle=angle)
    for seed in (9252,9251,9253,9254,9255,9256):
        yield item(seed)
        yield item(seed,gap=.96)
    for layout in ('fixture','jitter'):
        yield item(layout=layout,subarc=5)
        yield item(layout=layout,precision='fine')
    yield item(layout='fixture',viewpoint='rear')
    yield item(layout='fixture',kind='transfer',stop='transfer')
    yield item(layout='fixture',close=8.)
    yield item(layout='fixture',close=-1.12)
    yield item(layout='fixture',retract=False)
    yield item(layout='fixture',variant='missing_leaf')
    yield item(layout='fixture',gap=1.53)
    yield item(layout='fixture',variant='more_sections')
def signatures():
    return {**curve_sources(),'pistongland/scaleup.py':sha('pistongland/scaleup.py')}
def freeze():
    p=OUT/'gridM.json'
    runs=[dict(key='M%02d'%(i+1),**r)for i,r in enumerate(cases())]
    c=dict(source=signatures(),triggers={k:sha(STORE/k/'pickup.json')for k in ['L01','L02','L03','L04','L05','L06','L07','L08']},runs=runs)
    with p.open('x')as f:json.dump(c,f,indent=2)
    print(len(runs),sha(p),flush=True)
def design_for(j):
    c=design(j['seed'],j['layout'],j['precision'],j['variant'])
    a=j.get('angle','same')
    angle=(c.angle+dict(same=0.,mirror=-2.*c.angle,quarter=90./c.n,half=180./c.n)[a])%360.
    return Curved(**asdict(replace(c,angle=angle)),subarc=j['subarc'])
def run_case(j):
    k=j['key'];p=STORE/k;p.mkdir(exist_ok=False)
    src=signatures();c=design_for(j);t=perf_counter()
    x=ArcMachine(c);m=x.m;d=x.d;w=x.meter;route=standard(**j['route'])
    u,goal,phase=tape(x,route,j['viewpoint'])
    lo,hi=m.actuator_ctrlrange.T
    assert np.all((u>=lo)&(u<=hi)) and np.all(u[:,[6,14]]==u[:,[7,15]])
    h=round(.001/c.dt);total=len(u);assert abs(h*c.dt-.001)<1.e-10
    base=dict(name=k,request=j,design=asdict(c),model=digest(x.xml.encode()),dwell=h,source=src,engine=mj.__version__,
          bound_um=1000*x.bound(),throat_um=1000*(throat(c,route.gap)-c.r0-c.R),planned=total,
          compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu])
    (p/'config.json').write_text(json.dumps(base,indent=2))
    q=np.empty((total,m.nq));v=np.empty((total,m.nv));raw=np.empty((total*h,w.width));t1=perf_counter()
    with Path('logs/o_case'+k).open('x')as f:
        for i,cmd in enumerate(u):
            d.ctrl[:]=cmd;r=raw[i*h:(i+1)*h]
            w.advance(d,r);q[i]=d.qpos;v[i]=d.qvel;fault=stop(r)
            if fault or i+1==total or i%1000==999:
                print(k,i,phase[i],round(perf_counter()-t1,3),state(x,r[-1]),fault,file=f,flush=True)
                if fault:break
    end=perf_counter();steps=i+1;raw=raw[:steps*h];q=q[:steps];v=v[:steps]
    flag=mj.mjtState.mjSTATE_INTEGRATION;last=np.empty(mj.mj_stateSize(m,flag));mj.mj_getState(m,d,last,flag)
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()and src==signatures()
    np.savez_compressed(p/'trace.npz',commands=u[:steps],targets=goal[:steps],qpos=q,qvel=v,phases=phase[:steps],last=last,dwell=h)
    save_observer(p/'witness.npz',raw)
    hi=raw.max(0);lo=raw[-round(.1/c.dt):].min(0)
    g=dict(key=k,steps=steps,ticks=steps*h,elapsed=d.time,wall=end-t,solve=end-t1,fault=fault,
         config=sha(p/'config.json'),trace=sha(p/'trace.npz'),witness=sha(p/'witness.npz'),raw=digest(raw.data),
         control=digest(u[:steps].data),states=digest(q.data),rate_ok=limit_check(hi),finished=steps==total,
         rates=hi[[86,87,88,95]].tolist(),peak_fingers_N=hi[[44,46]].tolist(),min_fingers_end_N=lo[[44,46]].tolist())
    if j['kind']=='lift':
        lift=c.local(raw[-1,16:19])[2]-c.feed_h
        score=bool(g['finished']and not fault and lift>9. and min(lo[44],lo[46])>.00015 and g['rate_ok'])
        g.update(lift_mm=lift,carried=score)
    else:
        grade=judge(x,raw,q[:,:16],j['kind'])
        score=bool(g['finished']and not fault and grade['passed'])
        g.update(detail=grade,strict=score)
    (p/'summary.json').write_text(json.dumps(g,indent=2,allow_nan=False))
    print(k,c.subarc,c.step,j['kind'],j['seed'],j['route']['gap'],score,fault,g.get('detail',{}).get('failed'),
          round(hi[44],6),round(hi[27]*1.e6,3),round(g['wall'],1),flush=True)
def execute(row):
    try:run_case(row)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
if __name__=='__main__':
    if sys.argv[1]=='freeze':freeze()
    else:
        p=OUT/'gridM.json';a=json.loads(p.read_text())
        assert a['source']==signatures()
        with ProcessPoolExecutor(int(sys.argv[1]))as pool:
            list(pool.map(execute,[a['runs'][int(k)-1]for k in sys.argv[2:]]))
        assert a['source']==signatures()
