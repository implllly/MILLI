"""Deterministic randomization and a genuine variable approach prefix, in local fixture coordinates."""
from .path import *
from .grade import MODES
ACCURACY={'coarse':100.,'full':50.,'fine':25.,'refined':12.5}
OPTIONS={'nominal':{},'round':dict(profile='round'),'reversed':dict(clock=90.),'absent':dict(profile='missing'),
   'wrong_face':dict(flip=True),'lost_pad':dict(omitted=2),'grit':dict(pad_error=(0.,0.,.107)),
   'misground':dict(pad_error=(.04,.0,.0)),'high':dict(pad_error=(0.,0.,.021)),'worn':dict(shoe=.36),
   'broad':dict(bore=10.085),'tight':dict(bore=10.,diameter=9.995),'limit':dict(bore=10.015,diameter=9.986),
   'dry':dict(friction=.326),'interference':dict(bore=9.989,diameter=9.991),
   'flat':dict(distributed=False),'mesh96':dict(density=96,refine=0,sides=192),
   'mesh256':dict(density=256,refine=8,sides=384),'mesh448':dict(density=448,refine=8,sides=768)}
for u,p in [('d',{}),('b',dict(profile='round')),('r',dict(clock=90.))]:
    for i in (-69,-51,-48,-42,-30,-21,-19,-12,12,19,21,30,42,48,51,69):
        OPTIONS[f'{u}{i:+d}']=dict(spacing_error=i*.001,**p)
def design(seed,layout,precision,variant):
    if precision not in ACCURACY or variant not in OPTIONS or layout not in ('fixture','jitter','variable'):
        raise ValueError('datum inspection preset')
    u=OPTIONS[variant];c=Nest(step=ACCURACY[precision],**u)
    if layout!='fixture':
        v=np.random.default_rng([seed,319]).uniform(-1.,1.,13)
        c=replace(c,X=c.X+v[0]*8.,Y=c.Y+v[1]*8.,Z=c.Z+v[2]*2.,
            yaw=c.yaw+v[3]*3.,tray=(85.+(1.+v[4])*2.,-6.+v[5]*2.85,9.),
            stage=(-38.+v[6]*2.35,5.+v[7]*2.7,0.))
        if layout=='variable':
            c=replace(c,source=(v[8]*.162,v[9]*.095,v[10]*.193),
                friction=c.friction*(1.+v[11]*.21),shoe=c.shoe*(1.+v[12]*.135))
    c.check()
    return c
def reference(seed,mode):
    if mode not in MODES:raise ValueError('task')
    v=np.random.default_rng([seed,18457])
    shift=tuple(v.uniform([-8.2,-7.,-16.,-5.55],[8.2,7.,-7.,5.55]))
    return Recipe(mode=mode,hover=shift)
def split(phases,mode):
    name='select'if mode=='lift'else'above'
    q=np.flatnonzero(phases==name)
    assert len(q)==(447 if mode=='lift'else 95)
    return int(q[-1]+1)-(0 if mode=='lift'else 40)
def before(a,seed,mode):
    # End command generation at the hover. A full dwell before the cut keeps this prefix
    # independent of every downstream move, including the first approach after the handoff.
    p=reference(seed,mode);u,_,ph=tape(a,replace(p,mode='lift'if mode=='lift'else'hover'))
    return u[:split(ph,mode)]
def current(x):return x.c.local(x.d.qpos[17:20]).tolist()
def validate(x,r,mode):
    c=x.c;z=r[-1]
    if r[:,46:52].max()>.001 or r[:,63].max()>.001:return 'collision'
    if not np.all(z[28:32]>.01)and mode=='lift':return 'stock'
    if mode=='lift':
        if r[:,24:26].max()>.001:return 'premature'
    else:
        f=r[-round(.053/c.dt):]
        if f[:,24:26].min()<.08 or f[:,28:38].max()>.001:return 'grasp'
        p=z[12:15]*1.e3-c.target
        if abs(z[23])>np.radians(7.)or max(abs(p[:2]))>9. or not 23.<p[2]<35.:return 'pose'
    return ''
