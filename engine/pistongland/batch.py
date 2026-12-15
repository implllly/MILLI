"""Fixed scripts, negative controls, material and location sweeps. No action search."""
from .station import *
from contextlib import redirect_stdout
from concurrent.futures import ProcessPoolExecutor
import traceback
def scenarios(group):
    def row(label,*,expected=None,mode='install',variant='nominal',seed=0,layout='fixture',precision='full',**params):
        return dict(label=label,expected=expected,mode=mode,variant=variant,seed=seed,layout=layout,precision=precision,route=params)
    if group=='H':
        yield row('no pickup',expected=False,pick=False)
        yield row('loose',expected=False,gap=.96)
        yield row('stop lifted',expected=False,stop='lift')
        yield row('hold above',expected=False,stop='held')
        yield row('transfer only',expected=False,stop='transfer')
        yield row('pass overhead',expected=False,touch=False)
        yield row('shallow',expected=False,close=8.)
        yield row('no withdrawal',expected=False,retract=False)
        yield row('short stroke',expected=False,close=4.3)
        yield row('wrong dock',expected=False,stop='held',place_y=.74)
        yield row('empty transfer',expected=False,mode='transfer',gap=1.2,stop='transfer')
        yield row('press when forbidden',expected=False,mode='transfer')
        yield row('limit violation',expected=False,approach=1.)
        yield row('overtravel',expected=False,close=-1.12)
    elif group=='I':
        for seed in range(9251,9257):
            common=dict(seed=seed,layout='jitter')
            yield row('place',mode='transfer',stop='transfer',**common)
            yield row('fit',**common)
            yield row('loose',expected=False,gap=.96,**common)
            yield row('shallow',expected=False,close=8.,**common)
    elif group=='J':
        for v in ('narrow','wide','deep','shallow','dry','oiled','stiff','soft','steep','light','strong','missing_leaf',
                  'no_thinning','runout','dense','more_sections','few_sections'):
            yield row(v,variant=v)
    elif group=='K':
        for p in ('fine','convergence'):
            yield row('fit',precision=p)
            yield row('shallow',precision=p,close=8.)
            yield row('loose',precision=p,gap=.96)
        yield row('statistics',variant='full_solver_stats')
        yield row('contact',variant='short_time')
    else:raise ValueError(group)
def files():
    k=rate_sources()
    for f in ('pistongland/grade.py','pistongland/station.py','pistongland/batch.py','railmount/grade.py'):
        k[f]=sha(f)
    return k
def freeze(groups):
    for group in groups:
        rows=[dict(key=group+'%02d'%(i+1),**a)for i,a in enumerate(scenarios(group))]
        dest=OUT/('grid'+group+'.json')
        with dest.open('x')as dst:json.dump(dict(source=files(),runs=rows),dst,indent=2)
        print(group,sha(dest),len(rows),flush=True)
def execute(r):
    k=r['key'];f=STORE/k
    try:
        if (f/'config.json').is_file():
            cfg=json.loads((f/'config.json').read_text())
            if 'plan_error'in cfg:return k,'plan_error',cfg['plan_error']
            assert cfg['meta']==r
            if (f/(r['mode']+'.json')).is_file():return k,'already recorded'
        else:
            c=design(r['seed'],r['layout'],r['precision'],r['variant'])
            with Path('logs/o_case'+k).open('x')as out,redirect_stdout(out):
                run(k,asdict(c),r['route'],meta=r)
            cfg=json.loads((f/'config.json').read_text())
            if 'plan_error'in cfg:return k,'plan_error',cfg['plan_error']
        g=audit(k,r['mode'],True)
        return k,r['label'],r['expected'],g['strict'],g['fault'],g['failed']
    except Exception:return k,traceback.format_exc()
def batch(group,workers):
    p=OUT/('grid'+group+'.json');a=json.loads(p.read_text())
    src=a['source'];assert src==files()
    print(sha(p),flush=True)
    with ProcessPoolExecutor(workers)as pool:
        for r in pool.map(execute,a['runs']):print(*r,flush=True)
    assert src==files()
if __name__=='__main__':
    if sys.argv[1]=='freeze':freeze(sys.argv[2])
    else:batch(sys.argv[1],int(sys.argv[2]))
