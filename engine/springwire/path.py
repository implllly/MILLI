"""Reference with fixed joint targets computed before any scored motion. Local positions in mm."""
from .trace import *
from edgekey.dynamics import inertial
@dataclass(frozen=True)
class Script:
    dt:float=.001
    lag:float=1.
    mass:float=1.
    smooth:float=.009
    pace:float=1.
    gap:float=.876
    pick:float=.115
    ypick:float=0.
    zpick:float=0.
    shift:float=.036
    offset:float=0.
    tool_y:float=0.
    tool_x:float=.0
    stroke:float=.671
    down:float=4.43
    slide:float=1.84
    assist:bool=True
    press_first:bool=True
    handoff:float=6.8
    height:float=31.
    seat:float=12.938
    push:float=.48
    driving:float=.0
    pull:float=1.22
    up:float=.062
    open:float=16.8
    proof:bool=True
    release:bool=True
    removal:bool=False
    service:bool=False
    regrip:float=.047
    retarget:float=.0
    slide_y:float=-12.
    slide_x:float=35.
    extraction:bool=True
    xret:float=0.
    adjust:float=0.
    pen_wait:float=.0
    high:float=21.20
def spline(t):return t*t*t*(10.+t*(-15.+6.*t))
def path(c,p):
    # Two TCPs are commanded throughout. The extra pair of scalars are estimated reaction loads.
    s=np.r_[start(c),0.,0.]
    def leg(stage,duration,wire=None,gap=None,pen=None,grip=None,key=None):
        nonlocal s
        goal=s.copy()
        if wire is not None:goal[:3]=wire
        if gap is not None:goal[3]=gap
        if pen is not None:goal[4:7]=pen
        if grip is not None:goal[8]=grip
        if key is not None:goal[9]=key
        n=round(duration*p.pace/p.dt)
        for i in range(n):yield stage,s+(goal-s)*spline((i+1)/n)
        s=goal
    def rest(t,name='hold'):return leg(name,t)
    src=c.source+np.r_[p.pick,p.ypick,p.zpick]
    pre=c.press+np.r_[p.tool_x,p.tool_y,p.slide];press=pre.copy();press[2]=-p.stroke
    key=press+[0.,0.,p.stroke+9.1]
    def target(z):return np.r_[p.shift,p.offset,z]
    yield from rest(.17,'rest')
    yield from leg('descend',.32,src+[0.,0.,3.2],13.6)
    yield from leg('align',.123,src,10.26)
    yield from leg('grip',.204,gap=p.gap)
    yield from rest(.086,'bite')
    yield from leg('take',.194,src+[0,0,5.1])
    yield from leg('lift',.337,src+[0.,0.,p.height])
    yield from leg('carry',.864,target(p.height),pen=key)
    yield from leg('near',.321,target(p.handoff),pen=pre)
    if p.assist and p.press_first:
        yield from leg('touch',.123,pen=press+[0,0,p.stroke+.04])
        yield from leg('press',.155,pen=press,key=-p.down)
        yield from rest(.062,'dwell')
    yield from leg('lead',.24,target(.66))
    yield from leg('throat',.274,target(-6.46))
    if p.assist and not p.press_first:
        yield from leg('press',.175,pen=press,key=-p.down)
    yield from leg('spring',.26,target(-11.94),grip=-p.driving)
    yield from leg('seat',.127,target(-p.seat),grip=-p.push)
    yield from rest(.055,'settle')
    if p.assist:
        yield from leg('close',.157,pen=press+[0,0,p.stroke+.03],key=0.)
        yield from leg('up',.141,pen=pre)
    yield from rest(.065,'loaded')
    if p.proof:
        yield from leg('pull',.16,target(-p.seat+p.up),grip=p.pull)
        yield from rest(.125,'check')
        yield from leg('relax',.132,target(-p.seat+.027),grip=0.)
    def retreat(w):
        yield from leg(w+'release',.192,gap=p.open,grip=0.)
        yield from rest(.064,w+'clear')
        yield from leg(w+'withdraw',.33,s[:3]+[0,0,p.high],pen=start(c)[4:7])
        yield from leg(w+'leave',.417,s[:3]+[p.slide_x,p.slide_y,13.])
    if p.service:
        yield from retreat('mid_')
        yield from rest(.185,'installed')
        yield from leg('return_prep',.425,target(-p.seat+p.regrip+p.high),pen=key)
        yield from leg('realign',.362,target(-p.seat+p.regrip)+[0,p.retarget,0],gap=11.26,pen=pre)
        yield from leg('regrip',.196,gap=p.gap)
        yield from rest(.065,'restored')
    if p.removal or p.service:
        if p.extraction:
            yield from leg('touch2',.123,pen=press+[0,0,p.stroke+.03])
            yield from leg('press2',.155,pen=press,key=-p.down)
            yield from rest(.064,'unlocked')
        yield from leg('extract',.34,target(1.94))
        yield from leg('out',.29,target(14.),pen=pre,key=0.)
        yield from leg('back',.32,target(p.height),pen=key)
        yield from leg('return',.87,c.source+[p.xret,0,p.height],pen=start(c)[4:7])
        yield from leg('place',.431,c.source+[p.xret,0,1.12])
        yield from leg('deposit',.137,c.source+[p.xret,0,.043])
    if p.release:yield from retreat('')
    yield from rest(.245,'verify')
def solve_path(x,p,blocks):
    ref=[];samples=[];phases=[];last=None
    for k,u in blocks:
        try:q=x.desired(u[:4],u[4:8],last)
        except Exception as e:raise ArithmeticError((k,len(samples),u,e))from e
        if last is not None and np.max(abs(q-last))>.06:raise ValueError(('branch',k,len(samples)))
        ref.append(q);samples.append(u);phases.append(k);last=q
    return np.array(ref),np.array(samples),np.array(phases)
def targets(x,p,q,u):
    c=x.c;m=x.m;d=mj.MjData(m);J=np.empty((3,m.nv))
    v=inertial(x,q,p);kp=m.actuator_gainprm[:,0]
    for k in range(2):
        side=x.servo[k];i=side.arm
        for j in np.flatnonzero(u[:,8+k]):
            d.qpos[:16]=q[j];mj.mj_kinematics(m,d);mj.mj_comPos(m,d)
            a=u[j,k*4:k*4+3]
            pt=c.world(a+[0.,0.,0. if k else c.hold])*.001
            mj.mj_jac(m,d,J,None,pt,side.mount)
            v[j,i]+=J[2,i]*u[j,8+k]/kp[i]
    if not np.all((m.actuator_ctrlrange[:,0]<=v)&(v<=m.actuator_ctrlrange[:,1])):raise ValueError('servo limits')
    return v
