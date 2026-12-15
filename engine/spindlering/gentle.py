"""Slower landing at the known jaw diameter. No feedback or direct motion of the races."""
from .path import path
import numpy as np
from itertools import groupby
def trajectory(c,p):
    now=np.r_[c.home,0.,0.]
    def leg(stage,t,dst):
        nonlocal now
        n=round(t*p.pace/p.dt)
        for j in range(n):
            v=(j+1)/n;yield stage,now+(dst-now)*(v*v*v*(10.+v*(-15.+v*6.)))
        now=dst
    wt=9.81*c.mass*p.carry
    def g(k):v=now.copy();v[3]=k;return v
    def z(above,ff):
        v=now.copy();v[2]=c.hub[2]+above;v[8]=ff;return v
    for k,part in groupby(path(c,p),lambda t:t[0]):
        block=list(part);last=block[-1][-1]
        if k in ('grip','regrip'):
            yield from leg('pre_'+k,.132,g(2*c.gap+.14))
            yield from leg('touch_'+k,.185,g(2*c.gap-.22))
            yield from leg(k,.137,last)
        elif k in ('release','loosen'):
            yield from leg('relax_'+k,.144,g(2*c.gap-.21))
            yield from leg('open_'+k,.131,g(2*c.gap+.24))
            yield from leg(k,.186,last)
        elif k=='seat':
            v=last.copy();v[2]+=.049
            yield from leg('slow',.132,v)
            yield from leg(k,.159,last)
        elif k=='test':
            yield from leg('take_weight',.151,z(.063,.95*wt))
            yield from leg('play',.278,z(.142,wt+.15))
            yield from leg(k,.141,last)
        elif k=='lower':
            yield from leg('unload',.176,z(.143,wt))
            yield from leg('descend',.218,z(.012,wt))
            yield from leg(k,.19,last)
        else:
            yield from block
            now=last
