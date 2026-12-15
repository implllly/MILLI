"""Acceptance errors for local submissions. Negative examples only touch temporary copies."""
from precisionbench.evaluation import *
from .regression import ROOT
from tempfile import TemporaryDirectory
from shutil import copyfile
import sys
def copy_case(src,dest,k):
    for f in (k+'.json',k+'.npz'):copyfile(src/f,dest/f)
def new_seal(path,k):
    episode=path/(k+'.npz');seal=path/(k+'.json')
    q=read(seal)
    with np.load(episode,allow_pickle=False)as z:r=json.loads(str(z['report']))
    seal.write_text(json.dumps(dict(q,file=digest(episode),report=fingerprint(r))))
def mutate(p,k,field,fn):
    where=p/(k+'.npz')
    with np.load(where,allow_pickle=False)as z:v={a:z[a]for a in z.files}
    if field in ('report','events'):v[field]=json.dumps(fn(json.loads(str(v[field]))))
    else:v[field]=fn(v[field].copy())
    np.savez_compressed(where,**v)
    # A recomputed seal must not suffice. The dynamics replay and known roster must independently agree.
    new_seal(p,k)
def run(tag):
    root=ROOT/tag;original=read(ROOT/(tag+'_grade')/'summary.json')
    assert original['diagnostic']and original['counts']==dict(verified=8)
    assert all(not g['comparable']and g['strict_fraction']is None for g in original['groups'])
    with TemporaryDirectory(dir=ROOT)as tmp:
        x=Path(tmp);src=x/'submission';src.mkdir()
        copyfile(root/'plan.json',src/'plan.json')
        _,cs,track=index(src)
        for c in cs[1:]:copy_case(root,src,c.key)
        def invert(r):
            m=r['metrics'];m['strict']=not m['strict'];return r
        def inputs(r):
            r['config']['protocol']['observation']='state';return r
        def rewrite(a):
            a[0]['planned']=0;return a
        def reward(x):
            x[0]+=.2;return x
        def state(a):
            a[0]='0'*64;return a
        for c,(field,fn)in zip(cs[1:],[
             ('report',lambda r:dict(r,seed=r['seed']+1)),('events',rewrite),('observations',state),
             ('report',inputs),('actions',lambda a:a+.00001),('rewards',reward),('report',invert)]):
            mutate(src,c.key,field,fn)
        save(src/'extra.json',{})
        a=grade(src,x/'graded')
        assert not a['all_requested_verified']and a['extra']==['extra.json']
        assert a['counts']==dict(missing=1,invalid=7)
        assert sum(g['missing']for g in a['groups'])==1 and all(g['strict_fraction']is None for g in a['groups'])
        assert sum(g['invalid']for g in a['groups'])==7
        assert not any(g['comparable']for g in a['groups'])
        print('corruption tests',a['counts'],a['extra'])
    # Arithmetic and accounting on synthetic counts only. Never used by the published score.
    cases=select(station=15,primary=True)
    d={c.key:dict(status='verified',strict=not c.paired,early=False,fault='',retained=None)for c in cases}
    g=summarize(cases,d,Track())
    assert len(g)==4 and all(x['comparable']for x in g)
    t,=[x for x in g if x['split']=='stress']
    assert t['matched_pairs']==t['pass_to_fail']==4 and t['strict_fraction']==0.
    d[cases[0].key]={'status':'missing'}
    q,=[x for x in summarize(cases,d,Track())if x['split']=='dev']
    assert not q['comparable']and q['strict_fraction']is None
    print('accounting checks passed')
if __name__=='__main__':run(sys.argv[1])
