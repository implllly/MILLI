"""Check paired on-board imagery, skill routing, adapters, and independent replay. No learned policy is invoked."""
from .regression import *
from precisionbench.adapters import TwoView,VisualLoop
from precisionbench.bimanual import Bimanual

def audit(path,k,name,arm,seed):
    site=BY_NAME[name];dual=site.side=='LR'
    ref=site.open('proprio',steps=2,rate=50,name=name,arm=arm)
    try:
        q,_=ref.reset(seed=seed)
        a=hold(q,'joint')
        fixed=np.stack([a,a]);fixed[-1,0]+=.00001
        isolated=[q]
        for j in fixed:isolated.append(ref.step(j)[0])
        truth=ref.report()
        assert not truth['strict']and not truth.get('fault')
    finally:ref.close()
    kw=dict(steps=2,rate=50,name=name,arm=arm,width=192,samples=3,stride=2,render_threads=1,maximum_chunk=2)
    records=[];previous=None
    for profile in ('rgb','rgb_proprio'):
        from robot_views import wrist_for
        e=site.open(profile,**kw);cam=wrist_for(e)
        t0=time.monotonic()
        try:
            # fixed was issued by the evaluator before creation of the visual worker.
            # The stub ignores image contents. This measures API behaviour, never visual skill.
            calls=[];frames=[];selected=[]
            title='hold for two control ticks'
            if profile=='rgb_proprio':
                live=dual_contract(e)if dual else describe(e,cam)
                assert live.task==name and live.arm==arm and live.rate==50 and live.command=='joint'
                cls=Bimanual if dual else TwoView
                def infer(x):
                    assert x['prompt']==title
                    state=x['state']if dual else x['observation/state']
                    assert state.shape==((14,)if dual else(8,)) and np.isfinite(state).all()
                    images=x['images'].values() if dual else (x['observation/image'],x['observation/wrist_image'])
                    assert all(y.shape==(224,224,3)and y.dtype==np.uint8 for y in images)
                    calls.append(fingerprint(x))
                    return dict(actions=fixed.copy())
                decode=lambda y,z:y
                denied(lambda:cls(live,replace(live,calibration_sha256='f'*64),infer,decode,take=2))
                denied(lambda:cls(live,replace(live,units='unknown'),infer,decode,take=2))
                denied(lambda:cls(live,replace(live,task='unregistered'),infer,decode,take=2))
                skill=cls(live,live,infer,decode,take=2)
            else:
                denied(lambda:dual_contract(e)if dual else describe(e,cam))
                def perceive(images,prompt):
                    assert prompt==title and set(images)==set(e.protocol.cameras)
                    calls.append(fingerprint(images))
                    return None
                skill=VisualLoop(perceive,lambda feature,obs:fixed.copy())
            def route(o):
                rights(o,e.protocol);selected.append(fingerprint(o))
                return Invoke('fixture',title,2)
            def audit_ob(o):
                j=len(frames)
                rights(o,e.protocol)
                assert e.observation_space.contains(o)
                assert abs(o['time_s'][0]-.02*j)<1e-7 and abs(o['exposure_s'][0]-.04*(j//2))<1e-7
                if profile=='rgb_proprio':
                    for name2,z in isolated[j].items():np.testing.assert_array_equal(o[name2],z)
                assert np.array_equal(e.render(),o['images']['head'])
                frames.append({c:hash_array(y)for c,y in o['images'].items()})
            reset=e.reset;step=e.step
            def start(*args,**kw):
                res=reset(*args,**kw)
                audit_ob(res[0]);assert res[1]=={}
                return res
            def advance(x):
                res=step(x)
                audit_ob(res[0]);assert res[4]=={}
                return res
            e.reset=start;e.step=advance
            file=path/(profile+'.npz')
            with Harness(e,route,dict(fixture=skill))as h:
                result=h.run(seed,save=file)
                assert len(frames)==3 and frames[0]==frames[1]
                assert len(calls)==len(selected)==len(h.events)==1 and h.events[0]['policy']=='fixture'
                assert result['queries']==1 and result['action_sha256']==hash_array(fixed)
                assert result['metrics']==truth, [k for k in set(truth)|set(result['metrics'])if result['metrics'].get(k)!=truth.get(k)]
            if previous is not None:assert previous==frames
            previous=frames
            verify=replay(file)
            assert verify==dict(physics=True,observations=True,steps=2),verify
            records.append(dict(profile=profile,sha=sha(file),calls=calls,frames=frames,events=len(selected),
                observation_chain=result['observation_chain'],duration=time.monotonic()-t0,verified=verify))
        finally:e.close()
    save(path/'check.json',dict(task=name,n=k,seed=seed,arm=arm,configs=records,calibration=asdict(live),end=fingerprint(truth)))
    return round(sum(x['duration']for x in records),2)

def sample(x):
    root,k,name,arm,seed=x
    key=f'{k:02d}-{arm}';folder=root/key
    try:
        folder.mkdir(exist_ok=False)
        elapsed=audit(folder,k,name,arm,seed)
        print('matched',key,name,elapsed,flush=True)
        return True
    except Exception:
        print('FAIL',key,name,traceback.format_exc(),flush=True)
        return False
def batch(tag,n,accept):
    check();root=ROOT/tag;root.mkdir(exist_ok=False,parents=True);tasks=[]
    for k,task in enumerate(BY_NAME,1):
        if accept and k not in accept:continue
        for arm in (('ac','piper','l5','panda')if BY_NAME[task].index==1 else ('ac',)):
            tasks.append((root,k,task,arm,3770100+k))
    save(root/'plan.json',dict(version=sha(__file__),catalog=sha('precisionbench/catalog.py'),cases=[v[1:]for v in tasks]))
    with ProcessPoolExecutor(n)as pool:passed=list(pool.map(sample,tasks))
    print('verified',sum(passed),len(passed),flush=True)
    if not all(passed):raise RuntimeError('see individual failures')
if __name__=='__main__':batch(sys.argv[1],int(sys.argv[2]),list(map(int,sys.argv[3:])))
