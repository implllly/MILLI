"""Precomputed reference inputs. No pose writes to moving pieces or privileged corrective forces."""
from .cell import *
from edgekey.dynamics import inertial
@dataclass(frozen=True)
class Route:
    dt:float=.001
    smooth:float=.007
    lag:float=1.
    mass:float=1.
    mode:str='seat'
    # Gripper aperture at capture differs from tangency by a small elastic preload.
    contact:float=.176
    pickup:tuple=(0.,0.,0.)
    approach:tuple=(0.,0.,.099)
    carry:float=.771
    actuate:float=.237
    l_release:float=.229
    insert:float=.193
    radial:tuple=(0.,0.)
    grip:float=.171
    drop:float=.041
    takeup:float=-.027
    press:float=.093
    blank:float=.874
    twist:float=109.
    ramp:float=.507
    strokes:int=4
    retract:bool=True
    glass:bool=True
    stop:str=''
    attack:float=0.
    def interpolate(self,last,to,duration):
        n=round(1000.*duration)
        for i in range(n):
            z=(i+1.)/n
            yield last+(to-last)*(z*z*z*(10.+z*(6.*z-15.)))
def left(c,p):
    last=c.home[:4].copy()
    def travel(k,period,xyz=None,gap=None):
        nonlocal last
        u=last.copy()
        if xyz is not None:u[:3]=xyz
        if gap is not None:u[3]=gap
        for a in p.interpolate(last,u,period):yield k,np.r_[a,c.home[4:]]
        last=u
    yield from travel('reset',.071)
    f=np.array(c.stage)+p.pickup
    yield from travel('down',.302,f)
    yield from travel('edge',p.actuate,gap=c.capture-p.contact)
    yield from travel('graspleft',.062)
    yield from travel('extract',.377,[f[0],f[1],c.roof])
    if p.stop=='lift':return
    y=p.approach
    yield from travel('move',p.carry,[y[0],y[1],c.roof])
    yield from travel('align',.326,[y[0],y[1],4.12])
    yield from travel('place',p.insert,y)
    yield from travel('rest',.067)
    if p.stop=='seat':return
    yield from travel('release',p.l_release,gap=34.)
    yield from travel('away',.373,[y[0],y[1],c.roof])
    yield from travel('leave',.631,[f[0],f[1],c.roof])
    yield from travel('restleft',.206,c.home[:3])
    yield from travel('check',.181)
def right(c,p):
    last=c.home[4:].copy()
    def travel(k,period,xyz=None,gap=None,yaw=None):
        nonlocal last
        u=last.copy()
        if xyz is not None:u[:3]=xyz
        if gap is not None:u[3]=gap
        if yaw is not None:u[4]=yaw
        for a in p.interpolate(last,u,period):yield k,np.r_[c.home[:4],a]
        last=u
    f=np.array(c.parked)
    yield from travel('dip',.294,f)
    yield from travel('span',.115,gap=c.expand+p.grip)
    yield from travel('grip',.067)
    yield from travel('unrack',.368,[f[0],f[1],c.roof])
    if p.stop=='unrack':return
    x,y=p.radial
    start=c.contact_z+c.pitch*(p.attack+c.start_angle)/360.
    yield from travel('carry',.753,[x,y,c.roof],yaw=p.attack)
    yield from travel('preload',.376,[x,y,start+1.28])
    yield from travel('start',.17,[x,y,start+p.drop])
    if p.stop=='mouth':return
    spin=p.attack
    for i in range(p.strokes):
        phi=spin-p.twist
        # The terminal axial position is set by the glass, not an angle constraint.
        z=start+c.pitch*(phi-p.attack)/360.+p.takeup
        z=max(z,c.seat_z-p.press)
        yield from travel('turn'+str(i),p.ramp,[x,y,z],yaw=p.attack-p.twist)
        yield from travel('dwell'+str(i),.057)
        if p.stop=='turn'+str(i):return
        spin=phi
        yield from travel('fold'+str(i),.066,gap=c.expand-p.blank)
        if i+1<p.strokes:
            yield from travel('return'+str(i),p.ramp*.86,yaw=p.attack)
            yield from travel('grip'+str(i),.071,gap=c.expand+p.grip)
            yield from travel('pause'+str(i),.022)
    if not p.retract:return
    yield from travel('clear',.281,[x,y,c.roof])
    yield from travel('restore',.571,yaw=0.)
    yield from travel('home',.672,[f[0],f[1],c.roof],gap=c.home[7])
    yield from travel('stow',.208,c.home[4:7])
    yield from travel('audit',.204)
def moves(c,p):
    if p.glass:yield from left(c,p)
    if p.mode!='seat':yield from right(c,p)
def tape(x,p):
    qs=[];ys=[];names=[];q=None
    for k,y in moves(x.c,p):
        try:a=x.desired(y,q)
        except (ValueError,ArithmeticError)as er:raise ValueError((k,len(qs),y,er))from er
        if q is not None:assert max(abs(a-q))<.064
        qs.append(a);ys.append(y);names.append(k);q=a
    u=inertial(x,np.stack(qs),p)
    lower,upper=x.m.actuator_ctrlrange.T
    if not np.all((u>=lower)&(u<=upper)):
        i,j=np.stack(np.where((u<lower)|(u>upper))).T[0]
        raise ValueError((names[i],i,j,u[i,j],lower[j],upper[j]))
    assert np.all(u[:,[6,14]]==u[:,[7,15]])
    return u,np.stack(ys),np.array(names)
def dry(c,p):
    x=Machine(c)
    t=perf_counter();u,y,f=tape(x,p)
    print('tape',len(u),'elapsed',perf_counter()-t,'joint cmd',np.abs(np.diff(u,axis=0)*1.e3).max(axis=0).round(4),flush=True)
    return u,y,f
if __name__=='__main__':dry(Cell(),Route(mode='assemble'))
