"""Known-layout reference program. Coordinates are requests to AC-One's two Cartesian IK solvers."""
from .meter import *
from .reverse import retrieve
from edgekey.dynamics import inertial
@dataclass(frozen=True)
class Recipe:
    dt:float=.001
    smooth:float=.007
    lag:float=1.
    mass:float=1.
    slot:int=-1
    mode:str='seat'
    pull:float=8.7
    pick_z:float=.006
    pick_y:float=.0
    bite:float=1.43
    travel:float=.889
    height:float=39.
    lever:float=.226
    approach:float=2.63
    guide_z:float=.265
    release_gap:float=30.25
    slide_y:float=.25
    slide_z:float=.11
    offset_x:float=.24
    drop:float=.0
    roll:float=.0
    err:tuple=(0.,0.,0.)
    hold:float=.321
    gentle:bool=False
    nudge:float=.655
    nudge_x:float=0.
    nudge_z:float=.925
    regap:float=29.42
    reg_y:float=.66
    reg_x:float=.1
    stage_leave:float=1.4
    dock:float=.184
    correction:float=.0
    reload:float=.036
    tail:float=.33
    def ramp(self,t):
        N=round(1000.*t)
        for j in range(1,N+1):
            a=j/N
            yield a*a*a*(10.+a*(6.*a-15.))
def phases(c,p):
    j=c.target_slot if p.slot<0 else p.slot
    g=c.grasp(j)+[0.,p.pick_y,p.pick_z-c.notch]
    pre=c.presspoint()+[0.,4.1,.0];leg=c.presspoint(p.lever)
    gate=c.socket+[p.offset_x,p.slide_y,p.slide_z]
    dock=c.socket+[p.offset_x+1.56,p.approach,p.guide_z]
    last=np.r_[c.home,.0]
    def m(k,t,a=None,b=None,gap=None,spin=None,link=None):
        nonlocal last
        x=last.copy();u=x.copy()
        if a is not None:u[:3]=a
        if b is not None:u[4:7]=b
        if gap is not None:u[3]=gap
        if spin is not None:u[8]=spin
        for f in p.ramp(t):
            y=x+f*(u-x)
            if link:link(y,f)
            yield k,y
        last=y
    yield from m('rest',.094)
    yield from m('select',.478,g+[0.,0.,23.],pre+[0.,0.,21.])
    yield from m('lower',.327,g,pre)
    yield from m('approach',.156,gap=c.width+2.*c.inset+.56)
    if p.gentle:
        yield from m('feel',.176,gap=c.width+2.*c.inset+.065)
        yield from m('grip',.232,gap=c.width+2.*c.inset-p.bite)
    else:yield from m('grip',.126,gap=c.width+2.*c.inset-p.bite)
    yield from m('loaded',.088)
    exit=g+[p.pull,0.,.029]
    yield from m('extract',.273,exit)
    fly=exit.copy();fly[2]=p.height
    yield from m('lift',.401,fly)
    if p.mode=='extract':
        yield from m('inspect',.285);return
    def depress(y,u):
        y[4:7]=c.presspoint(u*p.lever)+[0.,4.1*(1.-u),0.]
    def arcmove(label,t,lo,hi,off1=.0,off2=.0,**kw):
        def step(y,u):y[4:7]=c.presspoint(lo+u*(hi-lo))+[.0,off1+(off2-off1)*u,.0]
        yield from m(label,t,link=step,**kw)
    if p.gentle:
        yield from arcmove('precontact',.226,.0,.0,4.1,.265)
        yield from arcmove('preload',.187,.0,.007,.265,.0)
        yield from arcmove('open',.359,.007,p.lever)
    else:yield from m('open',.384,b=leg,link=depress)
    waypoint=dock.copy();waypoint[2]=p.height
    yield from m('cross',p.travel,waypoint,spin=p.roll)
    if max(map(abs,p.err))>0.:
        yield from m('deviate',.306,waypoint+np.asarray(p.err))
        yield from m('above',.08)
        yield from m('align',.314,waypoint)
    else:yield from m('above',.08)
    if p.mode=='hover':return
    yield from m('present',.402,dock+[0.,0.,4.75])
    yield from m('lower_stage',.235,dock)
    yield from m('slide',.292,gate)
    yield from m('land',.176,gate-[0.,0.,p.drop])
    if p.mode=='held':return
    yield from m('let_go',.181,gap=p.release_gap)
    yield from m('left_clear',.331,gate+[0.,0.,22.])
    if p.mode=='open':
        yield from m('unlatched',p.tail);return
    def release(y,u):depress(y,1.-u)
    if p.gentle:
        yield from arcmove('ease',.321,p.lever,.09)
        yield from arcmove('release',.545,.09,.052)
        yield from arcmove('relax',.235,.052,.0,.0,4.1)
    else:yield from m('release',.461,b=pre,link=release)
    yield from m('settle',.137)
    yield from m('withdraw',.514,gate+[44.,11.,35.],pre+[-18.,8.,30.])
    yield from m('free',p.tail)
    if p.mode=='cycle':yield from retrieve(c,p,g,pre,m,arcmove)
def tape(x,p):
    qs=[];ys=[];names=[];q=None
    for k,y in phases(x.c,p):
        try:a=x.desired(y,q,y[8])
        except (ValueError,ArithmeticError)as er:raise ValueError((k,len(qs),y,er))from er
        if q is not None:assert max(abs(a-q))<.064,(k,len(qs),a-q)
        qs.append(a);ys.append(y);names.append(k);q=a
    u=inertial(x,np.stack(qs),p)
    lower,upper=x.m.actuator_ctrlrange.T
    if not np.all((u>=lower)&(u<=upper)):
        i,j=np.stack(np.where((u<lower)|(u>upper))).T[0]
        raise ValueError((names[i],i,j,u[i,j],lower[j],upper[j]))
    assert np.all(u[:,[6,14]]==u[:,[7,15]])
    return u,np.stack(ys),np.array(names)
def pilot(k,c,p):
    x=Rig(c);d=x.d;w=Monitor(x);start=perf_counter();u,y,ph=tape(x,p)
    print('motion',len(ph),round(perf_counter()-start,2),flush=True)
    h=round(.001/c.dt);z=np.empty((len(u)*h,w.width));q=np.empty((len(u),x.m.nq));j=0
    for i,cmd in enumerate(u):
        rows=z[i*h:(i+1)*h];d.ctrl[:]=cmd;w.advance(d,rows);q[i]=d.qpos;e=stop(rows)
        if e or i+1==len(u)or ph[i]!=ph[i+1]or i+1-j>=165:
            print(i+1,ph[i],e,stat(x,z[j*h:(i+1)*h]),round(perf_counter()-start,3),flush=True);j=i+1
        if e:break
    n=i+1;v=z[:n*h];a=pane(v,c.target_slot)
    t=w.summary();print('end',n,'fault',e,'rates',t['speed_ratio'],t['effort_ratio'],'overlap_um',v[:,16].max()*1.e6,
        'peak',name(x,v,19),'metrics',a.max(0).round(5).tolist(),flush=True)
    dest=OUT/'pilots';dest.mkdir(exist_ok=True);out=dest/(k+'.npz')
    if k!='-':
        assert not out.exists()
        np.savez_compressed(out,q=q[:n],commands=u[:n],targets=y[:n],phases=ph[:n],step=v[h-1::h],lo=v.reshape(n,h,-1).min(1),hi=v.reshape(n,h,-1).max(1),
            design=json.dumps(asdict(c)),recipe=json.dumps(asdict(p)),rates=json.dumps(t),fault=e)
if __name__=='__main__':pilot(sys.argv[1],Deck(**json.loads(sys.argv[2])),Recipe(**json.loads(sys.argv[3])))
