"""Same-command interventions on source seating and friction. Also check a pick corrected by exact fixture knowledge."""
from .dev import *
from .station import design,reference
FACTORS=('center','reference_mu','no_preturn','no_shift','adapt_pick')
def apply(c,p,factor):
    nominal=Nest()
    if factor=='center':c=replace(c,source=nominal.source)
    elif factor=='reference_mu':c=replace(c,friction=nominal.friction,shoe=nominal.shoe)
    elif factor=='no_preturn':c=replace(c,source=(*c.source[:2],.0))
    elif factor=='no_shift':c=replace(c,source=(.0,.0,c.source[2]))
    elif factor=='adapt_pick':p=replace(p,pick=(*c.source[:2],0.,c.source[2]))
    else:raise ValueError('source control')
    return c,p
def initialize():
    items=spec('G')['runs'];rows=[]
    for i in range(24,36):
        v=items[i];k=v['key'];c=design(v['seed'],v['layout'],'full','nominal');p=reference(v['seed'],v['task'])
        assert norm(asdict(c))==v['design']and norm(asdict(p))==v['recipe']
        for name in FACTORS:
            t,recipe=apply(c,p,name)
            # A stopped source still has a full target tape. Rebuild it from the unchanged arm program
            # and compare its digest before integrating. Do not reuse the shortened failure recording.
            row=dict(key=f'H{len(rows)+1:02d}',name=name,task=v['task'],design=asdict(t),
              recipe=asdict(recipe),matched=None,reference=k,layout=v['layout'],seed=v['seed'],
              expected=fetch(STORE/k/'config.json')['ordered']if name!='adapt_pick'else None)
            rows.append(row)
    deps={str(p):sha(p)for p in (OUT/'gridG.json',Path('datumplate/station.py'),Path('datumplate/dev.py'))}
    schedule('H',rows,__file__,deps)
def prefix(key):
    p=spec('H',True)['runs'][int(key[1:])-1];assert p['key']==key
    c=Nest(**p['design']);x=Rig(c);recipe=Recipe(**p['recipe'])
    u,_,_=tape(x,recipe);hash0=digest(u.data)
    if p['expected']:assert hash0==p['expected'],key
    print('checked',key,len(u),hash0,flush=True)
def stage(key):
    prefix(key)
    run(key)
    c=fetch(STORE/key/'config.json')
    if c['trial']['expected']:assert c['ordered']==c['trial']['expected']
if __name__=='__main__':
    if sys.argv[1]=='setup':initialize()
    else:
        with ProcessPoolExecutor(int(sys.argv[1]))as pool:list(pool.map(stage,sys.argv[2:]))
