"""No planner is invoked after public control begins. All fixture lengths in millimetres."""
from .drive import Rig,Pair,Policy,script,replace,Watch,measures,asdict,np,mj,Path,hashlib,json
from .form import PINS,Rot
from .dynamics import inertial
VERS='edge-1.0'
TOOLS='L two bridge clamps with four ESD pads, R cam pusher with a round point'
CAM_TAG='AC dual v1 + finish A252b'
TEXT={
 'feed':{'en':'Take the 2280 module by its edges. Engage the M key at an angle, fold it onto the post and rotate the rear lock. Release and withdraw both tools.',
         'zh':'捏住 2280 模块两侧，从料架取出，沿 M 键斜插，压平至支柱，转动尾扣后松开并撤离双手。'},
 'handoff':{'en':'The module is held near the slot. Engage the M key at an angle, fold onto the post and rotate the rear lock. Release and withdraw both tools.',
         'zh':'模块已夹持在插座附近。沿 M 键斜插，压平至支柱，转动尾扣后松开并撤离双手。'}}
W={n:i for i,(n,_,_)in enumerate(PINS)}
PARTS={'nominal':{},'thin':{'thickness':.78},'boundary':{'thickness':.82},'thick':{'thickness':.84},
       'b_key':{'key':'B'},'missing':{'missing':57},'inverted':{'roll':True},'offset':{'offset':.88},
       'snug_key':{'opening':1.15},'relaxed_key':{'opening':1.25}}
GRID={'screen':50,'full':25,'convergence':12.5}
def design(seed,layout,precision,variant):
    if precision not in GRID or variant not in PARTS:raise ValueError(('precision or part variant',precision,variant))
    # Parameters are self contained. Rebuilding a public environment never reads private rollouts.
    x=Rig(X=423.,Y=42.,yaw=75.,dx=3.,dy=4.,neutral=-8.,hr=24.,reverse=True,bearing=-112.,back=49.,offset_y=-32.,
          source=(-12.,43.,5.1),ceiling='merged',step=GRID[precision],**PARTS[variant])
    if layout=='fixture':return x
    if layout=='near':return replace(x,X=345.,Y=-33.,yaw=55.)
    if layout=='raised':return replace(x,X=422.,Y=52.,Z=57.,yaw=87.)
    if layout!='jitter':raise ValueError(('layout',layout))
    rng=np.random.default_rng(np.random.SeedSequence([seed,227,253]))
    a,b,c,d,e=rng.uniform(-1.,1.,5)
    return replace(x,X=x.X+4.*a,Y=x.Y+6.*b,yaw=x.yaw+2.7*c,source=(-12.+d*.79,43.+e*.72,5.1))
def baseline(**kw):
    p=Policy(pace=1.78,tight=14.4,fulcrum=1.397,advance=.485,approach_y=.024,press=-.055,
             slow_entry=2.25,mass=1,lag=1)
    return replace(p,**kw)
def target(seed):
    rng=np.random.default_rng(np.random.SeedSequence([seed,228,253]))
    return rng.uniform([-2.96,-1.46,.176,-3.4],[.56,1.46,2.41,3.4])
def approach(c,seed):
    p=baseline()
    for phase,u in script(c,p):
        if phase=='entry':break
        yield u
        last=u.copy()
    to=last.copy();to[:4]+=target(seed)
    for j in range(220):
        t=(j+1)/220.;s=t**3*(10.-15.*t+6.*t*t)
        yield (1.-s)*last+s*to
    for j in range(87):yield to
def prelude(x,seed):
    prev=None;out=[];p=baseline()
    for u in approach(x.c,seed):
        q=x.control(u,prev)
        if prev is not None and np.abs(q-prev).max()>.05:raise ValueError('prefix IK jump')
        out.append(q);prev=q
    controls=inertial(x,np.array(out),p)
    if np.any(controls<x.m.actuator_ctrlrange[:,0])or np.any(controls>x.m.actuator_ctrlrange[:,1]):
        raise ValueError('prefix range')
    return controls
def cutoff(seg):
    for ids,maximum,name in (([15,17,18,19,22],10.,'contact'),([25],80.,'overlap'),([10,11,12,13],15.,'grip')):
        if max(seg[:,j].max()for j in ids)>maximum:return name+'_limit'
    return ''
def prefix_result(c,d,raw):
    if not len(raw):return 'empty_prefix'
    if raw[-1,10:14].min()<=.005:return 'lost_grip'
    if raw[-1,34]!=0. or raw[-1,14]>.008 or raw[-1,16]>.02:return 'still_supported'
    if raw[:,36:103].max()>.001 or raw[:,18:20].max()>.001:return 'already_inserted'
    j=d.joint('free_card').qpos
    xyz=c.R.T@(j[:3]*1000.-c.at)
    if not (-10.<xyz[0]<-5.15 and abs(xyz[1])<2. and 5.<xyz[2]<8.):return 'outside_region'
    return ''
def front(c,d):
    q=d.joint('free_card').qpos
    xyz=c.R.T@(1000.*q[:3]-c.at)
    r=Rot.from_quat(np.roll(q[3:],-1)).as_matrix()
    return np.r_[xyz,Rot.from_matrix(c.R.T@r).as_euler('xyz',degrees=True)]
def v1_score(w,r):
    v=measures(w,r)
    # Preserve the historical "order" check. Report actual physical seating independently of all 67 circuits.
    filled=r[:,36:103]>.010
    v.update(peak_registered=int(filled.sum(1).max()),min_registered=int(filled[-min(len(r),round(.1/w.m.opt.timestep)):].sum(1).min()))
    return v


def reference(name,layout='fixture',precision='full',variant='nominal',seed=0,**settings):
    """Construct a private diagnostic without depending on a prior search or replay."""
    from .drive import OUT,run
    if not name.isalnum():raise ValueError('fresh alphanumeric experiment ID')
    c=design(seed,layout,precision,variant);p=baseline(**settings)
    u=OUT.parent/'layout'/('d'+name+'.jsonl')
    u.parent.mkdir(exist_ok=True,parents=True)
    with u.open('x')as f:
        print(json.dumps([asdict(c),dict(layout=layout,seed=seed,variant=variant,precision=precision)]),file=f)
    run(name,'d'+name+'.0',{},asdict(p))
if __name__=='__main__':
    import sys
    reference(sys.argv[1],**(json.loads(sys.argv[2]) if len(sys.argv)>2 else {}))
