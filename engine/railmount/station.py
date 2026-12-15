"""Public DIN task. The reference produces test inputs only, the scored episode belongs to the caller."""
from .drive import *
from .grade import judge
GRID={'screen':50.,'full':25.,'convergence':12.5}
PARTS={'nominal':{},'short_travel':{'travel':.57},'no_hook':{'hook':False},'no_catch':{'foot':False},
    'reversed':{'flip':True},'rail_348':{'rail':34.8},'rail_352':{'rail':35.2},'gauge_090':{'steel':.9},
    'gauge_108':{'steel':1.08},'hard':{'rate':1.4},'soft':{'rate':.56},'rough':{'mu':.28},'smooth_grip':{'pad_mu':.49},
    'rail_3545':{'rail':35.45},'rail_3445':{'rail':34.45},'crowded':{'space':24.}}
EYE=(0.05448751983232797,2.1555109763517977,1.3995024791173638,-0.2344966177269816,-0.8850243490934372,-0.7810610849410295)
TEXT={
  'feed':{'zh':'抓住灰色继电器底座，从料座取出 K05。对准标记挂上固定钩，翻转压扣，向上拉验两侧锁止。松手并撤离。',
          'en':'Pick K05 by the grey socket. Engage the fixed hook at its marked bay, rock in the catch and verify both sides with an upward pull. Release and withdraw.'},
  'handoff':{'zh':'K05 已夹持在导轨附近。对准标记挂上固定钩，翻转压扣，向上拉验两侧锁止。松手并撤离。',
             'en':'K05 is held near the rail. Engage the fixed hook at its marked bay, rock in the catch and verify both sides with an upward pull. Release and withdraw.'}}
def design(seed,layout,precision,variant):
    if variant not in PARTS or precision not in GRID:raise ValueError('relay variant or resolution')
    c=Design(X=443,Y=13,yaw=-52,cant=10,grip_x=0,grip_z=48.61,step=GRID[precision],**PARTS[variant])
    if layout=='fixture':return c
    if layout=='right':return replace(c,X=448,Y=-18,yaw=52,hand='R',idle=(260,229,152,0))
    if layout=='inspect':return replace(c,idle=EYE)
    if layout!='jitter':raise ValueError('panel layout')
    rng=np.random.default_rng(np.random.SeedSequence([seed,808,255]))
    a,b,t,u,v,r=rng.uniform(-1.,1.,6)
    return replace(c,X=c.X+a*3.2,Y=c.Y+b*4.8,yaw=c.yaw+t*1.9,source=(-134.+u*1.67,20.+v*5.41,3.56),bay=r*6.24)
def reference(**options):
    p=Script(push=2.4,pull=3.,down=.35,pick=-.001,pry=-.181,proof_offset=-3.1)
    return replace(p,**options)
def near(c,seed):
    rng=np.random.default_rng(np.random.SeedSequence([seed,809,255]))
    x,y,z,t=rng.uniform([-6.46,-2.15,3.54,8.88],[-2.54,2.15,7.59,12.19])
    return np.r_[pivot(t,x,y+c.bay,z),t,reference().gap]
def prefix(c,p,seed):
    for k,u in sequence(c,p):
        if k=='lower':break
        yield k,u
        last=u
    goal=near(c,seed)
    for j in range(250):
        t=(j+1)*.004;s=t**3*(10.-15.*t+6.*t*t)
        yield 'offset',(1.-s)*last+s*goal
    for j in range(92):yield 'hold',goal
def prelude(x,seed):
    p=reference()
    return compensate(x,p,*solve_path(x,p,prefix(x.c,p,seed)))
def begin(c,d):
    a=frame(c,d)
    return np.r_[a[:3],a[3:6]].tolist()
def initial(c,d,raw):
    if not len(raw):return 'empty'
    a=frame(c,d);p=-a[4]
    if not (-7.2<a[0]<-2.2 and abs(a[1]-c.bay)<2.5 and 5.<a[2]<12.5 and 8.<p<13.):
        return 'outside_handoff'
    if raw[-1,10:14].min()<.08 or raw[-1,42]>.001:return 'grip'
    if raw[:,37].max()>.001 or np.abs(raw[:,8]).max()>.00005:return 'contact'
    if raw[:,22].max()>.1 or raw[:,42].max()>5.2:return 'initial'
    return ''
def dev(name,layout='fixture',precision='full',variant='nominal',seed=0,settings=None):
    run(name,asdict(design(seed,layout,precision,variant)),asdict(reference(**(settings or {}))))
if __name__=='__main__':dev(sys.argv[1],**(json.loads(sys.argv[2]) if len(sys.argv)>2 else {}))
