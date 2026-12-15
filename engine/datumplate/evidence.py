"""Authenticity checks common to grading and offline sensor exposures."""
from .record import *
def record(k,deep=True):
    a=STORE/k;plan=spec(k[0],True);row=plan['runs'][int(k[1:])-1]
    c=fetch(a/'config.json');m=fetch(a/'summary.json')
    assert m['config']==sha(a/'config.json')and c['table']==sha(OUT/('grid'+k[0]+'.json'))and c['trial']==row
    assert k==m['key']==c['key']==row['key']and c['engine']==mj.__version__ and c['source']==files()
    assert m['ticks']==m['actuation']['ticks']==m['steps']*c['dwell']
    if row['matched']:assert c['ordered']==fetch(STORE/row['matched']/'summary.json')['control']
    if deep:
        assert all(m[n]==sha(a/(n+'.npz'))for n in ('witness','trace'))
        if m['finished']:assert m['control']==c['ordered']
    return c,m
