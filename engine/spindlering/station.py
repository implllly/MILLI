"""Task family, manufacturing deviations and nearby starts. No policy is included."""
from .grade import *
from .gentle import trajectory
SCALES={'full':20.,'convergence':10.,'fine':5.}
OPTIONS={'nominal':{},'crisp':{'pad_tau':560.},'soft':{'pad_tau':1030.},'foam':{'pad_tau':640.,'foam':.52},
    'padded':{'pad_tau':560.,'foam':.34},'short_lip':{'lips':False},'no_pins':{'pin_fingers':False},
    'wide_channel':{'groove':9.447},'shallow_channel':{'groove':9.499},'narrow_strip':{'t':1.144},
    'thick_strip':{'t':1.20},'tight':{'shaft':9.992,'radius_b':9.997},'easy':{'shaft':9.966,'radius_b':10.},
    'min_bore':{'radius_b':9.996},'short_race':{'width_b':11.952},'compliant':{'E':203000.},
    'dry':{'side_mu':.157,'strip_mu':.14},'lubricated':{'side_mu':.057,'strip_mu':.045},
    'dense':{'facets':7},'more_links':{'n':12},'few_links':{'n':6}}
def design(seed,layout,precision,variant):
    if precision not in SCALES or variant not in OPTIONS:raise ValueError('spindle variant or integration step')
    c=Cell(X=438.,Y=8.,Z=89.,ltheta=26.,pad_tau=780.,step=SCALES[precision])
    c=replace(c,**OPTIONS[variant])
    if layout=='fixture' or layout=='forward':return c
    if layout=='short':return replace(c,X=398.,Y=4.,Z=71.,ltheta=16.)
    if layout=='west':return replace(c,X=415.,Z=87.,ltheta=22.)
    if layout=='east':return replace(c,X=422.,Z=83.,ltheta=22.)
    if layout=='jitter':
        rng=np.random.default_rng(np.random.SeedSequence([seed,267,101]))
        x,y,z,v,a,b,j,d,f,h=rng.uniform(-1.,1.,10)
        return replace(c,X=431.+x*7.7,Y=7.+y*9.7,Z=84.+z*4.8,yaw=90.+v*2.4,cradle=(107.+a*3.,22.+b*13.,-5.2+j*3.),
                       shelf=(-104.+d*6.5,18.+f*14.,-4.7+h*3.))
    raise ValueError('spindle layout')
def reference(mode='complete',**kw):
    if mode not in ('complete','install','bearing'):raise ValueError(mode)
    p=Script(gentle=True,above=.045,height=.175,pull=2.3,pad=42.6,pad_up=41.24,press=.20,down=.156,
             ring=mode!='bearing',proof=mode=='complete')
    return replace(p,**kw)
def instruction(mode,k,lang):
    if lang=='zh':
        a='用左手从左座取出 6004 轴承，套上立轴，落在轴肩并松开。'
        ring='用右手将右座的轴用挡圈张开，越过轴端，在槽内释放，拔出两根钳针。'
        end='双手撤离，确认组件稳定。'
        if k=='handoff':
            a='左手夹着轴承，靠近立轴。套上轴，落在轴肩并松手。'if mode=='bearing'else''
            ring='轴承已放好，右手已扩张挡圈。越过轴端，在槽内释放，拔出两根钳针。'
        proof='先让双手离开。再用左手夹住轴承外圈，向上拉验挡圈，放回轴肩并松开。'
    else:
        a='Fit the 6004 bearing from the left nest on the upright spindle with the left hand. Seat and release it. '
        ring='Expand the right-hand circlip with the right tool. Pass over the shaft, release in the groove and pull out both pins. '
        if k=='handoff':
            a='Fit the held bearing over the spindle, seat it and release it. 'if mode=='bearing'else''
            ring='The bearing is seated. Fit the expanded circlip over the shaft, release in the groove and withdraw the pins. '
        proof='Back off. Grasp the outer race again, tug upward to test the clip, reseat and release. '
        end='Leave the assembly stable with both hands clear.'
    return a+(ring if mode!='bearing'else'')+(proof if mode=='complete'else'')+end
def nearby(c,mode,seed):
    # A live, physically carried race or bent ring is handed off, never teleported.
    p=reference(mode);bearing=mode=='bearing'
    for phase,u in trajectory(c,p):
        if phase==('carry'if bearing else'transfer'):break
        yield phase,u
        now=u
    rng=np.random.default_rng(np.random.SeedSequence([seed,102,267,int(bearing)]))
    dx,dy,h=rng.uniform(-1.,1.,3)*[5.3,4.8,2.71]
    goal=now.copy()
    if bearing:goal[:3]=[dx,dy,c.upper+.5*c.width_b+8.1+h]
    else:goal[4:7]=[p.center+dx,dy,c.upper+8.2+h]
    for j in range(726):
        s=(j+1)/726.
        yield 'handoff',now+(goal-now)*(s**3*(10.+s*(-15.+6.*s)))
    for _ in range(96):yield 'hold',goal
def prelude(x,mode,seed):
    p=reference(mode)
    q=[];seq=[];last=None
    for k,u in nearby(x.c,mode,seed):
        j=x.desired(u,last)
        if last is not None and abs(j-last).max()>.06:raise ArithmeticError('branch in spindle approach')
        q.append(j);seq.append(u);last=j
    return actions(x,p,np.array(q),np.array(seq))
def begin(x,mode):
    d=x.d;c=x.c
    bearing=mode=='bearing'
    body=d.body('bearing'if bearing else'crown')
    pos=position(c,body.xpos)
    rot=Rot.from_matrix(c.R.T@body.xmat.reshape(3,3)).as_euler('xyz',degrees=True)
    return np.r_[pos,rot].tolist()
def initial(x,r,mode):
    c=x.c
    k=begin(x,mode)
    if np.linalg.norm(k[:2])>9. or not 8.<k[2]<22.:return 'unexpected_handoff'
    if r[:,84].max()>.12:return 'collision'
    if mode=='bearing':
        if min(r[-1,21:23].sum(),r[-1,23:25].sum())<1. or r[-1,26]>.012:return 'missing_bearing'
    elif r[-1,39:41].min()<31. or r[-1,37]>.004 or r[-1,28:31].min()<.06 or r[-1,73]<.00851:return 'missing_ring_or_seat'
    return ''
def dev(name,seed=0,layout='fixture',precision='full',variant='nominal',mode='complete',settings=None,verbose=False):
    c=design(seed,layout,precision,variant);p=reference(mode,**(settings or{}))
    run(name,{k:getattr(c,k)for k in asdict(c)},asdict(p),verbose)
    return audit(name,mode)
if __name__=='__main__':dev(sys.argv[1],**json.loads(sys.argv[2]))
