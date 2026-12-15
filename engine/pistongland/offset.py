"""Lateral target error with an invariant optical feed pose and byte-identical reference commands.
The bench/mandrel moves with the error. The independently registered feeder stays fixed.
No corrective script, alignment oracle or learned action is used.
"""
from .curved import *
from .scaleup import signatures
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from contextlib import redirect_stdout
import sys
RADII={'aligned':0.,'r015':.15,'r035':.35,'r070':.7,'r120':1.2,'r200':2.,'r300':3.}
def errors(layout,seed):
    if layout not in RADII:raise ValueError('named fixture eccentricity required')
    direction=(seed%4)*.5*math.pi+np.random.default_rng([seed//4,2801]).uniform(.13,.49)
    return np.array([math.cos(direction),math.sin(direction),0.])*RADII[layout]
def offset_cell(layout,seed):
    c=Curved();delta=errors(layout,seed)
    if layout=='aligned':return c
    t=c.world(delta)
    return replace(c,X=t[0],Y=t[1],feed_pitch=c.feed_pitch-delta[0],feed_back=c.feed_back-delta[1],parked=tuple(c.parked-delta))
@lru_cache(maxsize=1)
def command0():
    x=ArcMachine(Curved())
    return x.d.ctrl.copy()
class Fixed(ArcMachine):
    def reset(self):
        super().reset()
        # Set joint encoders identically, even if coordinate roundoff changes IK by a few ulps.
        u=command0();self.d.ctrl[:]=u;self.d.qpos[:16]=u;self.meter.prepare(self.d)
        assert not self.d.ncon
        np.testing.assert_allclose(self.c.world(self.c.pickup),Curved().world(Curved().pickup),atol=1.e-11,rtol=0.)
        np.testing.assert_allclose(self.c.world(self.c.parked),Curved().world(Curved().parked),atol=1.e-11,rtol=0.)
def commands():
    p=STORE/'M25'
    src=json.loads((p/'summary.json').read_text())
    assert src['trace']==sha(p/'trace.npz')
    with np.load(p/'trace.npz')as z:
        labels=z['phases'];n=np.flatnonzero(labels=='audit')[-1]+1
        assert n==7835 and labels[n]=='to_side'
        return z['commands'][:n],z['targets'][:n],labels[:n]
def pin():
    return {**signatures(),'pistongland/offset.py':sha(__file__)}
def freeze():
    u,_,_=commands()
    grid=[dict(layout='aligned',seed=9840)]
    # Paired quadrants with a common oblique orientation at all error magnitudes.
    for seed in range(9840,9844):
        for layout in ('r015','r035','r070','r120','r200','r300'):
            grid.append(dict(layout=layout,seed=seed))
    runs=[]
    for i,row in enumerate(grid):
        c=offset_cell(**row)
        runs.append(dict(key='N%02d'%(i+1),**row,error_local_mm=errors(**row).tolist(),design=asdict(c)))
    p=OUT/'gridN.json'
    data=dict(source=pin(),runs=runs,trigger=sha(STORE/'M25/summary.json'),steps=len(u),control=digest(u.data))
    with p.open('x')as f:json.dump(data,f,indent=2)
    print(len(runs),sha(p),data['control'],flush=True)
def execute(j):
    grid=json.loads((OUT/'gridN.json').read_text());assert grid['source']==pin()
    key=j['key'];path=STORE/key;path.mkdir(exist_ok=False)
    u,goals,phase=commands();assert digest(u.data)==grid['control']
    c=offset_cell(j['layout'],j['seed'])
    assert json.loads(json.dumps(asdict(c)))==j['design']
    a=Fixed(c);m=a.m;d=a.d;h=round(.001/c.dt);n=len(u)
    cfg=dict(name=key,source=pin(),request=j,design=asdict(c),engine=mj.__version__,planned=n,dwell=h,
             model=digest(a.xml.encode()),compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu],
             q0=digest(d.qpos[:16].data),command0=digest(d.ctrl.data),tape=grid['control'])
    (path/'config.json').write_text(json.dumps(cfg,indent=2))
    q=np.empty((n,m.nq));v=np.empty((n,m.nv));raw=np.empty((n*h,96))
    t=perf_counter()
    with Path('logs/o_case'+key).open('x')as f:
        for i,y in enumerate(u):
            d.ctrl[:]=y;z=raw[i*h:(i+1)*h]
            a.meter.advance(d,z);q[i]=d.qpos;v[i]=d.qvel;fault=stop(z)
            if fault or i%1000==999 or i+1==n:
                print(key,i,phase[i],round(perf_counter()-t,2),state(a,z[-1]),fault,file=f,flush=True)
                if fault:break
    wall=perf_counter()-t;k=i+1;raw=raw[:k*h];q=q[:k];v=v[:k]
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()
    dtype=mj.mjtState.mjSTATE_INTEGRATION
    last=np.empty(mj.mj_stateSize(m,dtype));mj.mj_getState(m,d,last,dtype)
    np.savez_compressed(path/'trace.npz',qpos=q,qvel=v,commands=u[:k],targets=goals[:k],phases=phase[:k],last=last,dwell=h)
    save_observer(path/'witness.npz',raw)
    g=judge(a,raw,q[:,:16],'install')
    peak=raw.max(0);success=bool(k==n and g['passed']and not fault)
    item=dict(key=key,steps=k,ticks=k*h,finished=k==n,elapsed=d.time,solve=wall,wall=wall,fault=fault,strict=success,
          control=digest(u[:k].data),states=digest(q.data),raw=digest(raw.data),detail=g,rate_ok=limit_check(peak),
          rates=peak[[86,87,88,95]].tolist(),config=sha(path/'config.json'),trace=sha(path/'trace.npz'),witness=sha(path/'witness.npz'))
    if key=='N01':
        with np.load(STORE/'M25/trace.npz')as z:
            np.testing.assert_array_equal(q,z['qpos'][:k]);np.testing.assert_array_equal(v,z['qvel'][:k])
    assert cfg['source']==pin()
    (path/'summary.json').write_text(json.dumps(item,allow_nan=False,indent=2))
    print(key,j['layout'],j['seed'],success,k,fault,g['failed'],round(peak[79],4),round(peak[48],5),round(wall,2),flush=True)
if __name__=='__main__':
    if sys.argv[1]=='freeze':freeze()
    elif sys.argv[1]=='check':
        for key in RADII:
            c=offset_cell(key,9841);x=Fixed(c)
            print(key,errors(key,9841),digest(x.d.ctrl.data)[:15],x.d.ncon)
    else:
        idx=json.loads((OUT/'gridN.json').read_text())['runs']
        with ProcessPoolExecutor(int(sys.argv[1]))as pool:
            list(pool.map(execute,[idx[int(k)-1]for k in sys.argv[2:]]))
