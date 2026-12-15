"""M3 physical feeds. Seeded stock, target position, grasp error and near-hole approach.
No learning. Changing the start mode leaves every subsequent motor command untouched.
"""
from .pocket import *
from .baseline import native_hash
import sys
from concurrent.futures import ProcessPoolExecutor
GRID=ROOT/'fresh.json'
def deps():
    return {**native_hash(),**{k:sha(k)for k in ['fastener/starts.py','fastener/pocket.py',str(IPA/'000.npz')]}}
def schedule():
    table=[]
    def add(seed,layout='fixture',p=Motion(),precision='full',reason='reference'):
        c=design(seed,layout,precision)
        table.append(dict(key=f'P{len(table)+1:02d}',seed=seed,layout=layout,precision=precision,cell=asdict(c),
                          recipe=asdict(p),intent=reason))
    for i,layout in enumerate(('fixture','jitter','variable')):
        for j in range(12):add(36700+100*i+j,layout)
    for opt in ('coarse','fine'):
        for i in (0,1,12,13,24,25):
            t=table[i];add(t['seed'],t['layout'],precision=opt,reason='timestep')
    for purpose,args in [('no_pick',dict(width=.008)),('kept',dict(stop='hold')),('hover',dict(stop='arrival')),
        ('too_high',dict(depth=.001)),('lateral',dict(line=(.00094,.0,.0))),
        ('too_deep',dict(depth=.007)),('too_fast',dict(release=.125)),('loose',dict(width=.005975))]:
        add(36700,p=Motion(**args),reason=purpose)
    for j in range(12):add(36900+j,'variable',Motion(correction=True),reason='known_source')
    save(GRID,dict(prescribed=table,dependencies=deps(),engine=mj.__version__))
    print('frozen',len(table),sha(GRID))
def execute(t):
    name=t['key'];dst=ROOT/'pilot'/name
    assert not dst.exists()
    run(t['seed'],t['layout'],Motion(**t['recipe']),t['precision'],name)
    print('archived',name,sha(dst/'study.json'),flush=True)
def start(n,ids):
    spec=read(GRID);assert spec['dependencies']==deps()and spec['engine']==mj.__version__
    rows=[t for t in spec['prescribed']if not ids or t['key']in ids]
    assert rows and (not ids or len(rows)==len(ids))
    with ProcessPoolExecutor(n)as pool:list(pool.map(execute,rows))
    assert spec['dependencies']==deps()
if __name__=='__main__':
    if sys.argv[1]=='init':schedule()
    else:start(int(sys.argv[1]),sys.argv[2:])
