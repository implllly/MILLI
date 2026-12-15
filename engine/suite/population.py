"""Check legal reset and deterministic hold (40 ms), not the ability of a policy to solve a task.
Never replace a failed case by looking for a more convenient seed.
"""
from .regression import *
from precisionbench.arena import schedule,VERSION
from collections import Counter
def signature(e):
    m,d=e.a.m,e.a.d
    mm={k:getattr(m,k)for k in ('body_mass','body_inertia','body_pos','body_quat','geom_pos','geom_quat','geom_size',
      'geom_friction','geom_contype','geom_conaffinity','geom_solref','jnt_stiffness','jnt_range','mesh_vert','mesh_face',
      'tendon_stiffness','dof_damping','actuator_gainprm','actuator_biasprm','cam_pos','cam_quat','cam_fovy')}
    dynamics={k:getattr(d,k)for k in ('qpos','qvel','ctrl','qacc_warmstart','act')}
    return dict(model=fingerprint(mm),pose=fingerprint(dynamics),dt=float(m.opt.timestep),dimensions=[m.nq,m.nv,m.nu,m.ngeom],
          identity=fingerprint((mm,dynamics)))
def run(c):
    e=c.open('proprio','joint',hz=50,horizon=2)
    try:
        o,x=e.reset(seed=c.seed);rights(o,e.protocol)
        assert e.observation_space.contains(o)and not x and not getattr(e,'fault','')
        sig=signature(e);sig['observation']=fingerprint(o);sig['text']=o['instruction']
        assert e.specification()['task']==c.task and e.protocol.start==c.start
        a=hold(o);assert e.action_space.contains(a)
        for j in range(2):
            o,r,done,over,info=e.step(a);rights(o,e.protocol)
            assert not info and (done,over,r)==(False,j==1,0.), (done,over,r)
            assert e.observation_space.contains(o)and abs(o['time_s'][0]-(j+1)*.02)<1.e-9
        m=e.report()
        assert not m['strict'] and not m.get('fault'),m.get('fault')
        return dict(**sig,control=hash_array(a),final=fingerprint(o),outcome=fingerprint(m),spec=e.specification())
    finally:e.close()
def job(job):
    d,c=job;ts=time.monotonic()
    try:
        a=run(c);b=run(c)
        assert a==b,[k for k in a if a[k]!=b[k]]
        ms=round((time.monotonic()-ts)*1000)
        save(d/(c.key+'.json'),dict(entry=asdict(c),checks=a,replicas=2,wall_ms=ms))
        print('checked',c.key,c.split,ms,flush=True)
        return True
    except Exception:
        print('FAIL',c.key,traceback.format_exc(),flush=True);return False
def verify(d):
    rows=schedule()
    plan=read(d/'plan.json')
    assert plan['version']==VERSION and plan['arena']==sha('precisionbench/arena.py')and plan['source']==sha(__file__)
    assert [asdict(c)for c in rows.values()]==plan['entries']
    records={};blocked={};seen=set();uniq=set()
    for k,c in rows.items():
        v=read(d/(k+'.json'));q=v['checks'];i=q['identity']
        assert v['entry']==asdict(c)and v['replicas']==2
        key=(c.task,c.arm,i);assert key not in seen, ('identical start',key)
        seen.add(key)
        split='test'if c.paired else c.split
        gid=(c.station,c.arm,i)
        assert blocked.setdefault(gid,split)==split,('same state across splits',k)
        uniq.add(gid);records[k]=v
    for k,c in rows.items():
        if not c.paired:continue
        x=records[k]['checks'];y=records[c.paired]['checks']
        assert x['identity']!=y['identity']and x['dt']==y['dt'],k
    summary=dict(group=VERSION,n=len({(c.task,c.arm)for c in rows.values()}),
        count=len(records),replicas=sum(v['replicas']for v in records.values()),physical_states=len(uniq),
        by_split=dict(Counter(c.split for c in rows.values())),plan=sha(d/'plan.json'),
        pairs=sum(bool(c.paired)for c in rows.values()),records=fingerprint(records))
    print(summary,flush=True);return summary
def batch(tag,n,subset):
    rows=schedule();root=ROOT/'arena'/tag
    if not root.exists():
        root.mkdir(parents=True)
        save(root/'plan.json',dict(version=VERSION,entries=[asdict(c)for c in rows.values()],
                         source=sha(__file__),arena=sha('precisionbench/arena.py')))
    p=read(root/'plan.json')
    assert p['source']==sha(__file__)and p['arena']==sha('precisionbench/arena.py')
    # Interleave stations and start with the first two checks per task rather than waiting for the last site.
    cases=[c for c in rows.values()if(not subset or c.key.split('-')[0]in subset)and not(root/(c.key+'.json')).exists()]
    cases.sort(key=lambda c:(c.key.rsplit('-',1)[1],c.key))
    print('planned',len(cases),sha(root/'plan.json'),flush=True)
    with ProcessPoolExecutor(n)as pool:results=list(pool.map(job,[(root,c)for c in cases]))
    print('complete',sum(results),len(results),flush=True)
    if all(results)and not subset:save(root/'result.json',verify(root))
if __name__=='__main__':batch(sys.argv[1],int(sys.argv[2]),sys.argv[3:])
