"""Manufacturing and location variants, bilingual requests and live handoffs."""
from .grade import *
SCALES={'full':10.,'fine':5.,'convergence':4.}
OPTIONS=dict(nominal={},more_sections=dict(n=48,angle=3.8),few_sections=dict(n=32,angle=4.7),dense=dict(segments=192),
     full_solver_stats=dict(islands=False),short_time=dict(tau=24.,compliance=.63),narrow=dict(width=2.88),
     wide=dict(width=3.55),deep=dict(groove=12.72),shallow=dict(groove=13.16),dry=dict(cone_mu=.216,petal_mu=.175,root_material=.246),
     oiled=dict(cone_mu=.041,petal_mu=.042,root_material=.083),stiff=dict(c10=.575,c01=.541),
     soft=dict(c10=.314,c01=.297),steep=dict(slope=19.2),light=dict(stiffness=187.,preload=.167),
     strong=dict(stiffness=422.,preload=.341),missing_leaf=dict(missing=3),no_thinning=dict(contraction=0.),
     runout=dict(offset=11.25,angle=3.91))
def design(seed=0,layout='fixture',precision='full',variant='nominal'):
    if precision not in SCALES or variant not in OPTIONS:raise ValueError('unavailable integration step or seal option')
    c=Cell(step=SCALES[precision],**OPTIONS[variant])
    if layout in ('fixture','forward'):return c
    if layout=='alternate':return replace(c,X=414.,Y=14.,yaw=86.,Z=82.,feed_pitch=101.,feed_back=-7.,feed_h=9.4)
    if layout=='jitter':
        a,b,z,g,p,t,h,k,j=np.random.default_rng(np.random.SeedSequence([seed,281,11])).uniform(-1.,1.,9)
        return replace(c,X=423.+a*10.,Y=6.+b*11.,Z=84.+z*4.5,yaw=89.+g*3.,feed_pitch=97.+p*6.5,
          feed_back=1.+t*9.,feed_h=4.+h*5.7,angle=(c.angle+4.5*k)%360.,offset=c.offset+9.*j)
    raise ValueError('unknown fixture')
def request(mode,which,lang):
    assert mode in ('install','transfer')
    if lang=='zh':
        text='左手握着胶圈，套到黄铜导锥上，松手。' if which=='handoff' else '用左手从料座取出黑色胶圈，套到黄铜导锥上，松手。'
        if mode=='install':
            if which=='handoff':text='胶圈已挂在导锥上。'
            text+='对准右手压套，把整圈推过轴肩，压入环槽。'
        else:text+='留在导锥上，不要下压。'
        return text+'双手撤开，保持工件稳定。'
    text='Slip the held seal onto the brass cone and release it. 'if which=='handoff'else'Pick the black O-ring from the feeder with the left pads. Fit it on the brass cone and release. '
    if mode=='install':
        if which=='handoff':text='The seal rests on the cone. '
        text+='Align the right sleeve. Press the entire seal over the shoulder into the groove. '
    else:text+='Leave it on the cone. Do not press it down. '
    return text+'Withdraw both hands and leave the seal stable.'
def to_handoff(c,mode,seed):
    p=standard();transfer=mode=='transfer'
    for phase,u in moves(c,p):
        if phase==('carry' if transfer else 'above'):break
        last=u.copy()
        yield phase,u.copy()
    x,y,z=np.random.default_rng(np.random.SeedSequence([seed,281,15,int(transfer)])).uniform(-1.,1.,3)
    now=last.copy()
    if transfer:now[:3]=[5.1*x,4.*y,c.apex+6.3+2.8*z]
    else:now[4:7]=[4.6*x,4.2*y,c.apex+6.42+2.88*z]
    for j in range(922):
        t=(j+1)/922.
        yield 'offset',last+(now-last)*t**3*(10.+t*(6.*t-15.))
    for j in range(129):yield 'idle',now.copy()
def prelude(x,mode,seed):
    q=[];prev=None
    for k,u in to_handoff(x.c,mode,seed):
        t=x.desired(u,prev)
        if prev is not None and np.max(abs(t-prev))>.062:raise ArithmeticError('IK branch')
        q.append(t);prev=t
    return inertial(x,np.stack(q),standard())
def current(x,mode):
    if mode=='transfer':return body_state(x)['centre']
    return x.c.local(x.d.body('sleeve').xpos).tolist()
def inspect(x,r,mode):
    c=x.c
    if not len(r)or not limit_check(r.max(0)):return 'joint_limit'
    if np.max(r[:,79])>.034:return 'collision'
    at=current(x,mode)
    if not c.apex+2.5<at[2]<c.apex+10. or np.linalg.norm(at[:2])>7.6:return 'position'
    if mode=='transfer':
        if min(r[-1,44],r[-1,46])<.0002 or r[-1,42]>.0001:return 'not_carrying'
    elif r[-1,34]<.001 or r[-1,48]>.0001 or r[-1,38]>.0001 or r[-1,26]<.04:return 'not_on_guide'
    return ''
if __name__=='__main__':
    for i in range(9251,9263):
        c=design(i,'jitter')
        try:print(i,reachable(c),flush=True)
        except (ValueError,ArithmeticError)as exc:print(i,exc,flush=True)
