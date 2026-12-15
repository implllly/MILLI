"""Scripted proof motion for commissioning the bench. Every value is fixed before simulation."""
from .cell import *
@dataclass(frozen=True)
class Script:
    dt:float=.001
    smooth:float=.009
    lag:float=1.
    mass:float=1.
    pace:float=1.
    pad:float=37.
    pad_up:float=38.
    pickx:float=0.
    picky:float=0.
    pickz:float=0.
    carry:float=1.
    sx:float=0.
    sy:float=0.
    seat:float=0.
    press:float=.16
    ax:float=0.
    ay:float=0.
    az:float=0.
    expand:float=39.36
    center:float=-10.87
    align:float=0.
    above:float=0.
    at_rest:float=-10.975
    release:float=14.35
    adapter:float=1.
    unload:bool=True
    bearing:bool=True
    ring:bool=True
    proof:bool=True
    pull:float=2.45
    height:float=.25
    retract:bool=True
    down:float=.12
    finish:bool=True
    gentle:bool=False
def path(c,p):
    now=np.r_[c.home,0.,0.]
    def leg(name,t,left=None,gap=None,right=None,width=None,load=None,extra=None):
        nonlocal now
        after=now.copy()
        if left is not None:after[:3]=left
        if gap is not None:after[3]=gap
        if right is not None:after[4:7]=right
        if width is not None:after[7]=2.*width
        if load is not None:after[8]=load
        if extra is not None:after[9]=extra
        n=round(t*p.pace/p.dt)
        for j in range(n):
            u=(j+1)/n
            yield name,now+(after-now)*(u*u*u*(10.+u*(-15.+u*6.)))
        now=after
    def z(q,h):return q+[0.,0.,h]
    def pin(h):return np.r_[p.center,p.align,p.above+h]
    left=c.pickup+np.r_[p.pickx,p.picky,p.pickz]
    hub=c.hub+[p.sx,p.sy,p.seat];take=c.tip_source+[p.ax,p.ay,p.az]
    mid=z(c.hub,28.5)
    wt=c.mass*9.81*p.carry;wr=.00131*9.81*p.adapter
    yield from leg('rest',.083)
    if p.bearing:
        yield from leg('approach',.324,z(left,3.45),56.)
        yield from leg('land',.158,left,54.)
        yield from leg('grip',.193,gap=p.pad)
        yield from leg('grasp',.072,load=wt)
        yield from leg('lift',.343,z(left,28.5))
        yield from leg('carry',.72,z(hub,28.5))
        yield from leg('near',.256,z(hub,17.15))
        yield from leg('guide',.156,z(hub,14.08))
        yield from leg('shaft',.314,z(hub,1.15))
        yield from leg('seat',.155,hub)
        yield from leg('preload',.112,load=-p.press)
        yield from leg('release',.203,gap=62.,load=0.)
        yield from leg('still',.076)
        yield from leg('leave',.349,mid)
        yield from leg('park',.655,c.home[:3],c.home[3])
    if p.ring:
        yield from leg('locate',.302,right=z(take,3.2))
        yield from leg('enter',.144,right=take)
        yield from leg('pins',.061)
        yield from leg('expand',.227,width=p.expand)
        yield from leg('flexed',.106,extra=wr)
        yield from leg('raise',.281,right=z(take,20.))
        yield from leg('transfer',.68,right=pin(19.1))
        yield from leg('center',.236,right=pin(4.25))
        yield from leg('groove',.207,right=pin(0.))
        yield from leg('wait',.060)
        if p.unload:
            yield from leg('contract',.213,width=p.release)
            yield from leg('eject',.119,right=np.r_[p.at_rest,p.align,p.above],extra=0.)
        if p.retract:
            yield from leg('clear',.168,right=now[4:7]+[0.,0.,5.45])
            yield from leg('away',.253,right=now[4:7]+[0.,0.,15.])
            yield from leg('travel',.652,right=c.home[4:7],width=c.q0)
    yield from leg('installed',.173)
    if p.proof:
        yield from leg('return',.659,mid,61.)
        yield from leg('align',.358,c.hub,55.)
        yield from leg('regrip',.177,gap=p.pad_up)
        yield from leg('tight',.083)
        yield from leg('test',.236,z(c.hub,p.height),load=p.pull)
        yield from leg('pull',.146)
        yield from leg('lower',.198,c.hub,load=-p.down)
        yield from leg('settle',.06)
        if p.finish:
            yield from leg('loosen',.185,gap=61.,load=0.)
            yield from leg('retreat',.394,mid)
            yield from leg('withdraw',.63,c.home[:3],c.home[3])
    yield from leg('verify',.253)
def plan(x,p):
    xx=[];uu=[];kk=[];last=None
    from .gentle import trajectory
    for name,u in (trajectory if p.gentle else path)(x.c,p):
        try:q=x.desired(u,last)
        except Exception as e:raise ArithmeticError((name,len(uu),u,e))from e
        if last is not None and np.max(abs(q-last))>.06:raise ValueError(('branch',name,len(uu)))
        xx.append(q);uu.append(u);kk.append(name);last=q
    return np.array(xx),np.array(uu),np.array(kk)
def actions(x,p,q,u):
    c=x.c;m=x.m;d=mj.MjData(m);J=np.empty((3,m.nv))
    v=inertial(x,q,p);kp=m.actuator_gainprm[:,0]
    for k in range(2):
        side=x.servo[k];i=side.arm
        for j in np.flatnonzero(u[:,8+k]):
            d.qpos[:16]=q[j];mj.mj_kinematics(m,d);mj.mj_comPos(m,d)
            a=u[j,k*4:k*4+3]
            pt=c.world(a+([10.87,0.,0.]if k else[0.,0.,0.]))*.001
            mj.mj_jac(m,d,J,None,pt,side.mount)
            v[j,i]+=J[2,i]*u[j,8+k]/kp[i]
    if not np.all((m.actuator_ctrlrange[:,0]<=v)&(v<=m.actuator_ctrlrange[:,1])):raise ValueError('servo limits')
    return v
