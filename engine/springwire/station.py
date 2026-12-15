"""A three-way assignment is carried in text only. Changing the request never changes a body or its reset pose."""
from .drive import *
from .grade import judge
GRID={'screen':40.,'full':20.,'convergence':10.,'fine':5.}
PARTS={'nominal':{},'no_leaf':{'blade':False},'no_key':{'button':False},'no_bus':{'back':False},
       'smooth':{'friction':.48},'stiff_lead':{'slack':3.5},'soft_lead':{'slack':1.18},
       'soft_leaf':{'spring':.038},'hard_leaf':{'spring':.050},'slippery':{'bite':.31},
       'wide_crimp':{'barrel':1.454},'narrow_crimp':{'barrel':1.324},'tight':{'socket':3.77},'wide':{'socket':4.1}}
def design(seed,layout,precision,variant):
    if precision not in GRID or variant not in PARTS:raise ValueError('terminal variant or resolution')
    c=Cell(step=GRID[precision],**PARTS[variant])
    if layout=='fixture':return c
    if layout=='forward':return replace(c,X=418,Y=11,pick=(92,34,-.7))
    if layout=='forward_jitter':
        rng=np.random.default_rng(np.random.SeedSequence([seed,909,266]))
        x,y,t,u,v,z=rng.uniform(-1.,1.,6)
        return replace(c,X=410.+x*5.63,Y=9.+y*7.85,yaw=90.+t*1.89,pick=(93.+u*6.31,39.+v*3.5,-.42+z*1.26),
                  pos=int(rng.integers(-2,3)),row=int(rng.choice([14,17,21,29,33])))
    if layout=='bench_b':return replace(c,X=337,Y=-14,pos=2,yaw=86,pick=(98,-54,-1.5))
    if layout=='bench_c':return replace(c,X=363,Y=11,pos=-2,yaw=96,pick=(81,-40,1.5))
    if layout!='jitter':raise ValueError('terminal layout')
    rng=np.random.default_rng(np.random.SeedSequence([seed,909,264]))
    x,y,t,u,v,z=rng.uniform(-1.,1.,6)
    return replace(c,X=c.X+x*12.,Y=c.Y+y*12.,yaw=c.yaw+t*5.42,pick=(93.+u*7.35,-44.+v*7.95,-.31+z*1.3),
              pos=int(rng.integers(-2,3)),row=int(rng.choice([14,17,21,29,33])))
def reference(c,slot=0,direct=False,service=False,**options):
    y=c.pitch*slot
    p=Script(pick=0.,seat=12.855,high=38.,push=.13,offset=y,tool_y=y,assist=not direct,service=service)
    if direct:p=replace(p,driving=3.1,pull=1.66,regrip=.208)
    return replace(p,**options)
def dev(name,layout='fixture',precision='full',variant='nominal',seed=0,settings=None):
    # The recorded logger uses the centre channel for all traces. Score alternative requests through the public environment.
    c=design(seed,layout,precision,variant)
    run(name,asdict(c),asdict(reference(c,**(settings or {}))))
def requested(x,slot):
    if type(slot)!=int or slot not in (-1,0,1):raise ValueError('terminal index')
    w=Watch(x)
    if slot==0:return w
    # Translate the observer frame and reassign 3 channel groups BEFORE integration.
    # Geom IDs, object addresses, controls, mass and dynamics remain identical.
    a=1 if slot==1 else 2
    perm=[0,1,2];perm[0],perm[a]=perm[a],perm[0]
    w.code[:]=np.array(perm,dtype=np.int32)[w.code//100]*100+w.code%100
    w.pos[1:7]=w.pos[1:7].reshape(3,2)[perm].ravel()
    c=x.c;d=np.r_[0.,slot*c.pitch,0.];p=c.world(d)
    w.c=replace(c,X=float(p[0]),Y=float(p[1]),row=c.row+slot,pick=tuple(c.source-d))
    return w
def assignment(seed,name):
    if name=='sample':return int(np.random.default_rng(np.random.SeedSequence([seed,900,264])).integers(-1,2))
    if name in ('low','centre','high'):return ('low','centre','high').index(name)-1
    raise ValueError('terminal choice')
def description(c,slot,k,lang,service):
    label=f'X2-{c.row+c.pos+slot:02d}'
    if lang=='zh':
        a='从 W7 料座夹取红色管形端头。'if k=='feed'else'红色管形端头已夹持在端子排附近。'
        b=f'接入 {label}。不要触动相邻端子。向上拉验，松手并撤离。'
        e='重新夹线，压住对应橙色按钮解锁，拔出后放回 W7 并撤爪。'
    else:
        a='Pick the red ferrule from W7. 'if k=='feed'else'The red ferrule is held near the terminal bank. '
        b=f'Wire {label} without disturbing the neighbours. Test with an upward pull, release and withdraw.'
        e=' Grip the lead again, hold the matching orange button down, remove the lead, place it in W7 and withdraw.'
    return a+b+(e if service else '')
def prefix(c,p,seed):
    for k,u in path(c,p):
        if k=='near':break
        yield k,u
        last=u
    rng=np.random.default_rng(np.random.SeedSequence([seed,901,264]))
    a,b,h,x,y,z=rng.uniform([-3.15,-5.72,4.9,-3.85,-5.42,3.01],[3.15,5.72,10.04,-.91,5.42,5.77])
    goal=last.copy();goal[:3]=(a,b,h);goal[4:7]=c.press+[x,y,z]
    for j in range(415):
        t=spline((j+1)/415.)
        yield 'near',(1.-t)*last+t*goal
    for j in range(94):yield 'hold',goal
def prelude(x,seed):
    c=x.c;p=reference(c)
    q,u,k=solve_path(x,p,prefix(c,p,seed))
    return targets(x,p,q,u)
def begin(c,d):
    return np.r_[position(c,d.joint('floating').qpos[:3]),position(c,d.site('vertex').xpos)].tolist()
def initial(c,d,raw):
    if not len(raw):return 'empty'
    a,b,h,x,y,z=begin(c,d)
    if not (abs(a)<3.4 and abs(b)<6. and 4.65<h<10.34 and -4.08<x-c.release_x<-.64 and abs(y)<5.8 and 2.74<z<6.11):return 'outside'
    if raw[-1,14:18].min()<.11 or raw[-1,34]>.001:return 'grip'
    if raw[:,19:28].max()>.002 or raw[:,30:32].max()>.002:return 'contact'
    if raw[:,40].max()>.095 or raw[:,34].max()>7.5:return 'safety'
    return ''
if __name__=='__main__':dev(sys.argv[1],**json.loads(sys.argv[2]))
