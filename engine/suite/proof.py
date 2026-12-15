"""Rerun one fixed-tape witness for each task. Expose precision changes, failures and source provenance.
The claim is technical feasibility on the named instance only. Never aggregate these selections as policy performance.
"""
from .regression import *
from precisionbench.fixture_test import Tape
from precisionbench import LongProtocol
import shutil

SHARED=Path('experiments/shared')
BATCH={
    'connector':{2:'Q2-F09',3:'Q1-Arlog01',9:'Q1-cellE',10:'AC1-Q4-R05-raw',11:'AC1-M254-Q01-raw'},
    'cabinet':{12:'AC1-D258-P01-L41',13:'AC1-X2r01-D01-L41',14:'AC1-X2r01-D03-L41'},
    'bearing':{15:'AC1-AA01',16:'AC1-AA02',17:'AC1-AA03'},
    'seal':{18:'OR2-M09-install',19:'OR2-M26-transfer',20:'OR3-N10'},
    'lens':{21:'OP1-E09-full',22:'OP1-F01-full'},
    'branch':{23:'WP1-C01-proof-full',24:'WP1-C09-retain-full',25:'WP1-C02-ordered-full'},
    'slide':{26:'MS2-N05-cycle-full',27:'MS2-C07-extract-full',28:'MS2-C02-seat-full',29:'MS2-Q01-guided-full'},
    'datum':{30:'DP1-C01-inspect-full-rgb',31:'DP1-C03-lift-full',32:'DP1-C04-first-full',33:'DP1-C02-seat-full'},
    'thread':{4:'M3v1-P25-full-rgb',5:'M3v1-B1-full',6:'M3v1-B2-full',7:'M3v1-A3-full',8:'M3v1-L01-full'}
}
CASES={k:v for g in BATCH.values()for k,v in g.items()}
def report(src):
    with np.load(src,allow_pickle=False)as f:
        r=json.loads(str(f['report']))
        assert r['steps']==len(f['actions'])==len(f['rewards'])
        assert hash_array(f['actions'])==r['action_sha256']
        assert fingerprint(tuple(map(str,f['observations'])))==r['observation_chain']
        return r
def remake(src,dest,**opts):
    info=report(src);cfg=info['config']
    with np.load(src,allow_pickle=False)as f:u=f['actions']
    options={**cfg['options'],**opts}
    kw=dict(cfg['protocol']);kw['cameras']=tuple(kw['cameras'])
    cls=LongProtocol if cfg.get('timer')else ProtocolSpec
    params=cls(**kw)
    with Harness(make(cfg['task'],params,**options),Tape(u))as h:
        trial=h.run(info['seed'],save=dest)
        assert trial['action_sha256']==info['action_sha256']and trial['steps']==info['steps']
        assert trial['config']['options']==options
        return trial
def inspect(src,dest,idx,arm,substitute=None):
    start=time.monotonic()
    before=report(src);v=before['config'];k=v['task'];p=v['protocol']
    assert k==tuple(BY_NAME)[idx-1]and v['options']['arm']==arm
    assert p['observation']in ('proprio','rgb_proprio','rgb') and p['command']!='policy_local'
    assert p['start']==BY_NAME[k].role(k) and p['reward']=='sparse'
    changes=dict(substitute or {})
    if v['options']['precision']!='full'and 'precision'not in changes:changes['precision']='full'
    dest.mkdir(exist_ok=False,parents=True);out=dest/'episode.npz'
    plan=dict(path=str(src),sha=sha(src),idx=idx,site=BY_NAME[k].index,task=k,arm=arm,changes=changes,
            seed=before['seed'],before_config=v,before_strict=before['metrics']['strict'],source=sha(__file__))
    save(dest/'plan.json',plan)
    if changes:
        trial=remake(src,out,**changes)
        print('reissued',idx,changes,trial['steps'],trial['metrics']['strict'],round(time.monotonic()-start,3),flush=True)
    else:
        shutil.copyfile(src,out);assert sha(out)==plan['sha']
    proof=replay(out)
    r=report(out);m=r['metrics']
    assert proof==dict(physics=True,observations=True,steps=r['steps'])
    assert before['action_sha256']==r['action_sha256']and sha(src)==plan['sha']
    assert m['strict']in (True,False)
    record=dict(idx=idx,site=BY_NAME[k].index,tag=dest.name,task=k,arm=arm,sha=sha(out),steps=r['steps'],seed=r['seed'],
           config=r['config'],strict=m['strict'],proof=proof,version=m['v'],fault=m.get('fault'),ticks=m.get('ticks'),
           mechanical=fingerprint(m),sha_actions=r['action_sha256'],sha_chain=r['observation_chain'],seconds=time.monotonic()-start)
    save(dest/'check.json',record)
    print('proof',dest.name,idx,arm,r['steps'],m['strict'],round(record['seconds'],1),flush=True)
    return record
def one(task):
    tag,idx,name,arm,sub=task
    src=SHARED/(name+'.npz')if '/'not in name else Path(name)
    return inspect(src,ROOT/'proof'/tag/f'{idx:02d}-{arm}',idx,arm,sub)
def safe(t):
    try:
        rec=one(t)
        return rec['strict']
    except Exception:
        print('FAIL',t,traceback.format_exc(),flush=True)
        return None
def batch(tag,workers,ids):
    check();assert len(ids)==len(set(ids))
    trials=[(tag,i,CASES[i],'ac',{})for i in ids]
    root=ROOT/'proof'/tag;root.mkdir(parents=True,exist_ok=False)
    save(root/'plan.json',dict(jobs=trials,source=sha(__file__)))
    with ProcessPoolExecutor(workers)as p:results=list(p.map(safe,trials))
    print('rerun',len(trials),'identical',len(trials)-results.count(None),'strict',results.count(True),flush=True)
    if None in results:raise ValueError('case did not run')
if __name__=='__main__':
    tag,n,*jobs=sys.argv[1:]
    keys=[k for g in jobs for k in (BATCH[g] if g in BATCH else [int(g)])]
    batch(tag,int(n),keys)
