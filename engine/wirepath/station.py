"""Branch dressing presets. All handoffs originate from a physical dual-arm pickup in the same model."""
from .grade import *
from .path import Recipe,tape
ACCURACY={'fast':(24,50.),'screen':(36,50.),'full':(36,25.),'spatial':(48,50.),'fine':(48,25.),'60_fast':(60,50.),'60_fine':(60,25.),
          '24_fine':(24,25.)}
OPTIONS={'nominal':{},'loose':dict(throat=3.9),'narrow':dict(throat=2.44),'flex':dict(EI=.00012),'rigid':dict(EI=.00042),
    'slim':dict(diameter=3.45),'heavy':dict(diameter=3.75),'weak':dict(hinge=.012),'firm':dict(hinge=.073),
    **{term+str(i+1):{term:i}for term in ['broken','jam']for i in range(3)}}
def design(seed,layout,precision,variant):
    if precision not in ACCURACY or variant not in OPTIONS or layout not in ('fixture','jitter','compact','spread'):
        raise ValueError('unknown wire cell parameter')
    n,dt=ACCURACY[precision]
    c=Plate(n=n,step=dt,**OPTIONS[variant])
    if layout!='fixture':
        v=np.random.default_rng([seed,7627]).uniform(-1.,1.,9)
        c=replace(c,X=c.X+v[0]*10.,Y=c.Y+v[1]*11.,Z=c.Z+v[2]*2.4,yaw=c.yaw+v[3]*4.,
            shift=tuple(v[4:7]*.51),gate1=c.gate1+v[7]*.78,row=c.row+v[8]*.79,
            spacing={'jitter':32.,'compact':26.,'spread':36.5}[layout])
    c.check()
    return c
def ask(mode,start,lang):
    if mode not in MODES or start not in ('feed','handoff')or lang not in ('zh','en'):raise ValueError('branch task')
    if lang=='zh':
        a='从料架取起标有 B03 的线缆，'if start=='feed'else'接手已经抬起的 B03 线缆，'
        b='绕过导向柱，固定在三只卡口内。'if mode=='retain'else'绕过导向柱，按 K1、K2、K3 的顺序扣牢。'
        d='将包胶端先放到停放位，再向上拉验 K3，放回停放位。'if mode=='proof'else'将包胶端放到停放位。'
        return a+b+d+'不要碰电气模块。松开并撤回两只手。'
    a='Pick up branch B03 from its feed bed. 'if start=='feed'else'Continue with the lifted B03 branch. '
    b='Route around the guide and secure it in all three clips. 'if mode=='retain'else'Route around the guide. Snap the cable through K1, K2, K3 in that order. '
    d='Lower the overmold to its stand, proof-load K3 by lifting the end, then replace it. 'if mode=='proof'else'Park the overmold on its stand. '
    return a+b+d+'Avoid the electronics. Release and clear both hands.'
def reference(seed):
    r=np.random.default_rng([seed,7485])
    return Recipe(peel=True,tug=16.,err=tuple(r.uniform([-2.1,-4.8,-15.2],[2.1,4.8,-6.7])))
def split(phases):
    q=np.where(phases=='above')[0]
    assert len(q)==90
    return int(q[-1]+1)
def before(a,seed):
    u,_,ph=tape(a,reference(seed))
    return u[:split(ph)]
def current(a):
    d=mj.MjData(a.m);d.qpos[:]=a.d.qpos;mj.mj_kinematics(a.m,d)
    return a.c.local(d.body('plug').xpos).tolist()
def inspect(a,r):
    c=a.c;z=r[-1]
    if z[9]*1000.<c.origin[2]+7. or z[89:91].min()<.011 or z[94]>1.e-6:return 'boot'
    if z[86]!=1. or z[84]*1000.<c.gates[0,2]+7.:return 'span'
    if abs(z[83]-z[20])>.00085 or abs(z[84]-z[21])>.00085:return 'cage'
    if r[:,24:30].max()>.009 or r[:,95].max()>.0001:return 'early'
    if r[:,100].max()>.001 or r[:,127].max()>.001 or r[:,3].max()>1/.036:return 'contact'
    return ''
