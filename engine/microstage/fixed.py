"""Amended reset for dimensions. The robot starts at the reference plate's absolute home joint configuration.
For long blanks record the shift required to clear the cassette's stop before simulation.
"""
from .record import *
from .designs import add,route,deck
@dataclass(frozen=True)
class Fixture(Deck):
    @property
    def preload_mm(self):return max(.0,(self.length-76.55)*.5)
    @property
    def home(self):
        return Deck.home.fget(replace(self,thick=1.,length=76.))
    def initial_slide(self,j):
        return super().initial_slide(j)+[self.preload_mm,0.,0.]
def revised():
    d=spec('D');src=STORE/'C01';cfg=fetch(src/'config.json')
    old=Rig(Deck(**cfg['trial']['design']))
    with np.load(src/'trace.npz')as a:q=a['commands'][0]
    rows=[];audit=[]
    for i in (14,15,16,17,18,19,29):
        prior=d['runs'][i-1];base=Deck(**prior['design'])
        try:
            u=Rig(base);err=float(np.max(abs(u.d.ctrl-q)))
            assert err>1.e-8;cause=dict(difference=err,contact=[])
        except ValueError as exc:
            assert exc.args[0][0]=='initial contact'
            cause=dict(difference=None,contact=exc.args[0][1])
        delta=.225 if i==29 else 0.
        cfg=Fixture(**prior['design']);assert abs(delta-cfg.preload_mm)<1.e-8
        v=Rig(cfg)
        np.testing.assert_array_equal(v.d.qpos[:16],old.d.qpos[:16])
        assert max(abs(v.d.ctrl-q))<1.e-8 and not v.d.ncon
        add(rows,'E',prior['name'],cfg,route(),matched='C01',factor=prior['factor'],value=prior['value'],supersedes=prior['key'])
        audit.append(dict(key=prior['key'],old=cause,new=rows[-1]['key'],delta=delta))
    return rows,audit
def chart():
    dep={k:sha(k)for k in ('microstage/designs.py',str(OUT/'gridD.json'),str(STORE/'C01'/'summary.json'),'logs/ms_D1')}
    a,f=revised();file=OUT/'excluded.json'
    if file.exists():assert fetch(file)==norm(f)
    else:save(file,f)
    dep[str(file)]=sha(file)
    schedule('E',a,'microstage/fixed.py',dep)
def run(key):
    start=perf_counter();grid=spec(key[0],False);item=grid['runs'][int(key[1:])-1];assert item['key']==key
    c=Fixture(**item['design']);x=Rig(c);w=Monitor(x);d=x.d;m=x.m
    u,y,names=command(item,x);h=round(.001/c.dt);n=len(u)
    assert n<=16000 and np.all(u[:,[6,14]]==u[:,[7,15]])and np.isfinite(u).all()
    lo,hi=x.m.actuator_ctrlrange.T;assert np.all((u>=lo)&(u<=hi))
    p=STORE/key;p.mkdir(exist_ok=False,parents=True)
    cfg=dict(key=key,trial=item,**signatures(),table=sha(OUT/('grid'+key[0]+'.json')),
          model=digest(x.xml.encode()),ordered=digest(u.data),dwell=h,planned=n,
          compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu,m.ncam])
    save(p/'config.json',cfg)
    q=np.empty((n,m.nq));v=np.empty((n,m.nv));z=np.empty((h*n,w.width))
    t=perf_counter()
    with Path('logs/ms_case_'+key).open('x')as f:
        print('start',n,c.target_slot,c.step,round(t-start,2),file=f,flush=True)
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
    print('recorded',key,k,fault,round(out['actuation']['speed_ratio'],3),round(z[:,16].max()*1.e6,4),round(solve,2),flush=True)
def dispatch(jobs,keys):
    assert len(set(keys))==len(keys)and all(not(STORE/k).exists()for k in keys)
    with ProcessPoolExecutor(int(jobs))as pool:list(pool.map(run,keys))
if __name__=='__main__':
    if sys.argv[1]=='grid':chart()
    else:dispatch(sys.argv[1],sys.argv[2:])
