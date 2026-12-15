"""Lengthen only segments whose requested finger motion exceeds the headroom.
Full finger-to-finger spans are in mm. Time advances at the native command rate of 1 kHz.
"""
from itertools import groupby
from math import ceil
import numpy as np

def bounded(stream,col,vmax=41.):
    assert 3.<vmax<=53.
    last=None
    for name,part in groupby(stream,key=lambda row:row[0]):
        samples=list(part)
        if last is None:last=samples[0][1]
        goal=samples[-1][1];n=len(samples)
        need=int(ceil(.5*abs(last[col]-goal[col])*1.875e3/vmax))
        if n>=need:yield from samples
        else:
            # Only retime a single quintic segment, never replace a non-linear path by a chord.
            path=np.stack([v for _,v in samples]);t=(np.arange(1,n+1)/n)[:,None]
            np.testing.assert_allclose(path,last+(goal-last)*t**3*(10.+t*(6.*t-15.)),atol=1.e-8,rtol=0.)
            for j in range(need):
                t=(j+1)/need
                yield name,last+(goal-last)*t**3*(10.+t*(6.*t-15.))
        last=goal
def rail(x,seed=None,settings=None,limit=41.):
    from railmount import station as st
    p=st.reference(**(settings or{}))
    stream=st.sequence(x.c,p) if seed is None else st.prefix(x.c,p,seed)
    q,u,k=st.solve_path(x,p,bounded(stream,4,limit))
    return st.compensate(x,p,q,u,k),k
def wire(x,seed=None,settings=None,limit=41.,slot=0,service=False):
    from springwire import station as st
    p=st.reference(x.c,slot=slot,service=service,**(settings or{}))
    stream=st.path(x.c,p)if seed is None else st.prefix(x.c,p,seed)
    q,u,k=st.solve_path(x,p,bounded(stream,3,limit))
    return st.targets(x,p,q,u),k
