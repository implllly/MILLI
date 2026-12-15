"""A follow-up to the unexpected I07 pickup. Material phase, ring spacing and timestep are independent.
These studies end after extracting the seal and must never count as full-cycle successes.
"""
from .batch import *
def throat(c,gap):
    # Project the lower lip's piecewise linear arc onto the horizontal plane.
    # Minimum is attained on a segment, not necessarily at its nearest vertex.
    a=math.radians(c.reach_deg);t=math.radians(c.trap)
    r=13.75+(c.r0+c.clearance)/math.cos(t/c.cut)*math.cos(t)
    u=np.linspace(-a,a,c.radial+1)
    p=np.stack([np.sin(u),np.cos(u)],1)*r/math.cos(a/c.radial)+[0.,gap]
    v=np.diff(p,axis=0);s=-np.sum(v*p[:-1],axis=1)/np.sum(v*v,axis=1)
    closest=np.linalg.norm(p[:-1]+np.clip(s,0.,1.)[:,None]*v,axis=1)
    return min(closest)
def estimate(c,gap):
    d=throat(c,gap)-c.R-c.r0
    error=math.hypot(c.R,c.chord*c.reach*.5)-c.R
    return dict(ideal_um=1000*d,outer_excess_um=1000*error,lower_bound_um=(d-error)*1000.)
def keys():
    base=design(9252,'jitter')
    for n in (40,64,48,80):
        for ang in ('same','mirror','quarter','half'):
            phi={'same':0.,'mirror':-2.*base.angle,'quarter':90./n,'half':180./n}[ang]
            yield n,phi,10. if n<64 else 5.,.96,ang
    for gap in (-.037,1.53):
        for n in (40,64,80):yield n,0.,10. if n==40 else 5.,gap,'control'
    for n,step in [(40,5.),(48,5.),(64,4.),(80,4.)]:yield n,0.,step,.96,'time'
def register():
    items=[]
    for j,(n,phi,step,gap,kind)in enumerate(keys(),1):
        base=design(9252,'jitter')
        c=replace(base,n=n,angle=(base.angle+phi)%360.,step=step)
        items.append(dict(key='L%02d'%j,kind=kind,gap=gap,config=asdict(c),**estimate(c,gap)))
    d=OUT/'gridL.json'
    with d.open('x')as f:json.dump(dict(source={**files(),__file__:sha(__file__)},
        triggered=sha(STORE/'I07'/'install.json'),items=items),f,indent=2)
    print(sha(d),len(items))
def evaluate(t):
    key=t['key'];p=STORE/key
    if not p.exists():
        with Path('logs/o_case'+key).open('x')as f,redirect_stdout(f):
            run(key,t['config'],dict(gap=t['gap'],stop='lift'),meta=t)
    meta=json.loads((p/'summary.json').read_text());cfg=json.loads((p/'config.json').read_text())
    assert t==cfg['meta']and cfg['source']==rate_sources()
    c=Cell(**t['config']);r=read_observer(p/'witness.npz')
    assert digest(r.data)==meta['raw']
    lift=c.local(r[-1,16:19])[2]-c.feed_h
    high=r.max(0);lo=r[-round(.1/c.dt):].min(0)
    held=bool(meta['finished'] and not meta['fault'] and lift>9. and min(lo[44],lo[46])>.00015 and meta['rate_ok'])
    row=dict(key=key,kind=t['kind'],n=c.n,deg=c.angle,step=c.step,gap=t['gap'],carried=held,lift_mm=lift,
         ideal_um=t['ideal_um'],outer_excess_um=t['outer_excess_um'],lower_bound_um=t['lower_bound_um'],
         left_N=high[44],right_N=high[46],fault=meta['fault'],max_um=high[27]*1.e6,raw=meta['raw'],trace=meta['trace'])
    if (p/'pickup.json').exists():assert row==json.loads((p/'pickup.json').read_text())
    else:(p/'pickup.json').write_text(json.dumps(row,indent=2))
    print(key,t['kind'],c.n,c.step,t['gap'],held,round(lift,4),round(high[44],5),meta['fault'],flush=True)
if __name__=='__main__':
    if sys.argv[1]=='freeze':register()
    else:
        grid=json.loads((OUT/'gridL.json').read_text())
        assert grid['source']=={**files(),__file__:sha(__file__)}
        with ProcessPoolExecutor(int(sys.argv[1]))as pool:list(pool.map(evaluate,grid['items']))
