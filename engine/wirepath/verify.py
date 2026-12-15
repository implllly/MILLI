"""Validate every file against the scheduled design and recompute the three task grades."""
from .record import *
from .grade import *
def provenance():return {f:sha(f) for f in ('wirepath/verify.py','wirepath/grade.py')}
def record(k,deep=True):
    a=STORE/k;plan=spec(k[0],True);row=plan['runs'][int(k[1:])-1]
    c=fetch(a/'config.json');m=fetch(a/'summary.json')
    assert m['config']==sha(a/'config.json') and c['table']==sha(OUT/('grid'+k[0]+'.json'))and c['trial']==row
    assert k==m['key']==c['key']==row['key']and c['engine']==mj.__version__ and c['source']==files()
    assert m['ticks']==m['actuation']['ticks']==m['steps']*c['dwell']
    if row['matched']:assert c['ordered']==fetch(STORE/row['matched']/'summary.json')['control']
    if deep:
        assert all(m[n]==sha(a/(n+'.npz'))for n in ('witness','trace'))
        if m['finished']:assert m['control']==c['ordered']
    return c,m
def inspect(k):
    p=STORE/k;c,m=record(k)
    x=Rig(Plate(**c['trial']['design']));a=x.m
    assert digest(x.xml.encode())==c['model']
    assert c['compiled']==[a.nq,a.nv,a.ngeom,a.nmeshface,a.neq,a.ntendon,a.nu,a.ncam]
    with np.load(p/'trace.npz')as f:
        q=f['qpos'];v=f['qvel'];u=f['commands'];last=f['last'];n=m['steps']
        assert len(q)==len(u)==len(v)==n and digest(q.data)==m['states']and digest(v.data)==m['v_sha']and digest(u.data)==m['control']
        assert np.all(np.isfinite(q))and np.all(np.isfinite(v))
    mj.mj_setState(a,x.d,last,mj.mjtState.mjSTATE_INTEGRATION)
    assert not x.d.qfrc_applied.any()and not x.d.xfrc_applied.any()
    assert np.array_equal(q[-1],x.d.qpos)and np.array_equal(v[-1],x.d.qvel)and np.array_equal(u[-1],x.d.ctrl)
    assert x.d.time==m['elapsed']
    r=read_observer(p/'witness.npz')
    assert len(r)==m['ticks']and digest(r.data)==m['raw']
    assert r.max(0).tolist()==m['peak']and r.min(0).tolist()==m['minimum']
    assert stop(r[-c['dwell']:])==m['fault']
    if not m['fault']:assert not stop(r)
    assert np.max(np.abs(r[::c['dwell'],24:30][1:]-q[:-1,16:22]))<1.e-12
    # Contact frames refer to the state at each step's left endpoint.
    for i in [0,n//4-1,n//2-1,3*n//4-1,n-2]:
        x.d.qpos[:]=q[i];mj.mj_forward(a,x.d)
        obs=r[(i+1)*c['dwell']]
        np.testing.assert_allclose(obs[7:10]*1.e3,x.c.local(x.d.body('plug').xpos),atol=1.e-9,rtol=0.)
        for j,label in enumerate(('pinch','cage')):
            expected=np.mean([x.d.site(label+str(t)).xpos for t in range(2)],0)
            np.testing.assert_allclose(obs[16+3*j:19+3*j]*1.e3,x.c.local(expected),atol=1.e-9,rtol=0.)
    grades={}
    for mode in MODES:
        g=norm(judge(x,r,m['actuation'],mode))
        assert g['passed']==all(g['checks'].values())
        grades[mode]=dict(strict=m['finished']and not m['fault']and g['passed'],detail=g)
    out=dict(key=k,summary=sha(p/'summary.json'),implementation=provenance(),tasks=grades)
    return out
def verify(k):
    a=inspect(k);p=STORE/k/'grades.json'
    if p.exists():assert fetch(p)==a
    else:save(p,a)
    q=a['tasks']['proof']['detail']
    print('checked',k,*[int(g['strict'])for g in a['tasks'].values()],q['failed'],(q.get('probe')or{}).get('retention_N'),flush=True)
if __name__=='__main__':
    with ProcessPoolExecutor(int(sys.argv[1]))as pool:list(pool.map(verify,sys.argv[2:]))
