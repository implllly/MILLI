"""Physics-independent, open-loop reference for the branch. Does not read cable positions, loads, or score."""
from .meter import *
from edgekey.dynamics import inertial
@dataclass(frozen=True)
class Recipe:
    dt:float=.001
    smooth:float=.007
    lag:float=1.
    mass:float=1.
    pinch:float=.72
    cavity:float=4.24
    close:float=3.62
    open:float=10.
    depth:float=.33
    push:float=.211
    lift:float=26.
    carry:float=.832
    arch:float=9.1
    slack:float=.028
    locus:float=.0
    stroke:tuple=(0.,0.,0.)
    trim:float=0.
    end:float=.12
    err:tuple=(0.,0.,0.)
    mode:str='assembly'
    sequence:tuple=(1,2)
    peel:bool=False
    tug:float=11.
    draw:float=.0
    pullback:float=.61
    pinch_slow:bool=True
    wait:float=.427
    def interp(self,t):
        n=round(1000.*t)
        for i in range(1,n+1):
            a=i/n
            yield a*a*a*(10.+a*(6.*a-15.))
def steps(c,p):
    last=c.home.copy();s=c.s1;D=c.row-c.origin[1];x0=c.origin[0];A=c.gate1-x0
    def move(k,t,left=None,right=None,grip=None,gap=None,fun=None):
        nonlocal last
        u=last.copy()
        if left is not None:u[:3]=left
        if right is not None:u[4:7]=right
        if grip is not None:u[3]=grip
        if gap is not None:u[7]=gap
        for d in p.interp(t):
            y=last+(u-last)*d
            if fun:fun(y,d)
            yield k,y
        last=y
    yield from move('rest',.10)
    yield from move('down',.305,c.boot,c.feeder)
    if p.pinch_slow:
        yield from move('approach',.211,grip=c.boot_width+1.22,gap=p.cavity)
        yield from move('take',.146,grip=c.boot_width+.94-p.pinch)
    else:yield from move('take',.254,grip=c.boot_width+.94-p.pinch,gap=p.cavity)
    yield from move('loaded',.089)
    # Shorten the projected span as the branch bends. The two fingers never drag the simulation state.
    def curve(dy,z):
        return s-math.sqrt(s*s-(s*s-A*A)*(z*z+dy*dy)/(D*D))
    def update(y,amount):
        delta=curve(y[5]-c.origin[1],y[6]-c.origin[2])
        y[4]=x0+s-delta+p.locus
        y[0]=c.boot[0]-delta-p.slack*amount
    def raised(u):return u+np.array([0.,0.,p.lift])
    yield from move('lift',.442,raised(c.boot),raised(c.feeder),fun=update)
    yield from move('transfer',p.carry,raised(c.terminal),raised(c.gates[0]),fun=lambda y,s:update(y,1.))
    if max(abs(v)for v in p.err)>0.:
        x,y,z=p.err
        # Distinct, physically reached transfer poses. Return using the same continuous model.
        pair=last.copy()
        def offset(u,a):update(u,1.);u[4]+=a*x
        yield from move('present',.31,pair[:3]+[0.,y,z],pair[4:7]+[0.,y,z],fun=offset)
        yield from move('above',.09)
        yield from move('reorient',.32,pair[:3],pair[4:7],fun=lambda u,a:offset(u,1.-a))
    else:yield from move('above',.09)
    if p.mode=='transfer':return
    def target(idx,offset):return np.array([c.gate1+idx*c.spacing,c.row+p.stroke[idx],c.origin[2]+offset])
    target_l=c.terminal+[-p.slack,0.,p.arch]
    yield from move('start',.396,target_l,target(0,6.9),fun=lambda y,s:update(y,1.))
    def arc(y,s):
        update(y,1.)
        y[0]-=(y[2]-y[6])**2/(2.*(c.length+c.lead-c.s1))
    yield from move('seat1',.366,target_l,target(0,-p.depth),fun=arc)
    yield from move('hold1',.091)
    if p.mode=='held':return
    yield from move('spread',.185,gap=p.open)
    yield from move('up',.291,right=target(0,16.))
    if p.mode=='one':return
    for j in p.sequence:
        n=str(j+1)
        h=p.arch*(.62 if j==1 else .33)
        a=c.terminal+[-p.slack-h*h/(2.*(c.length+c.lead-c.s1-c.spacing*j)),p.trim,h]
        yield from move('next'+n,.395,a,target(j,16.),gap=p.close)
        yield from move('seat'+n,.342,right=target(j,4.85-p.push))
        yield from move('hold'+n,.071)
        yield from move('release'+n,.284,right=target(j,16.))
    yield from move('land',.299,c.terminal+[-p.slack,p.trim,p.end],target(0,22.),gap=p.open)
    if p.peel:
        yield from move('unload',.077)
        def takeup(y,a):
            y[0]=c.terminal[0]-p.slack+p.draw*(y[2]-c.origin[2]-p.end)/(p.tug-p.end)-p.pullback*((y[2]-c.origin[2])**2-p.end**2)/(c.terminal[0]-c.gate1-2*c.spacing)
        yield from move('draw',.360,c.terminal+[0.,p.trim,p.tug],fun=takeup)
        yield from move('tension',.204)
        yield from move('replace',.346,c.terminal+[-p.slack,p.trim,p.end],fun=takeup)
        yield from move('settle',.108)
    if p.mode=='no_release':return
    yield from move('loose',.218,grip=17.)
    yield from move('retract',.469,c.terminal+[0.,0.,24.],c.parked)
    yield from move('free',p.wait)
def tape(x,p):
    qs=[];ys=[];names=[];q=None
    for k,y in steps(x.c,p):
        try:a=x.desired(y,q)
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
def pilot(c,p,name=None):
    x=Rig(c);m=x.m;d=x.d;w=Monitor(x);t=perf_counter();u,y,phase=tape(x,p)
    print('planned',len(u),round(perf_counter()-t,2),'gap speed',np.max(np.abs(np.diff(u[:,[6,14]],axis=0)),0)*1.e6,flush=True)
    h=round(.001/c.dt);z=np.empty((len(u)*h,w.width));q=np.empty((len(u),m.nq));a=0;t0=perf_counter()
    for i,cmd in enumerate(u):
        r=z[i*h:i*h+h];d.ctrl[:]=cmd;w.advance(d,r);q[i]=d.qpos;fault=stop(r)
        if fault or i+1==len(u)or phase[i+1]!=phase[i]or i-a>=139:
            print(i+1,phase[i],fault,stat(x,z[a*h:i*h+h]),'time',round(perf_counter()-t0,2),flush=True);a=i+1
        if fault:break
    k=i+1;z=z[:k*h];q=q[:k]
    print('rates',w.summary()['speed_ratio'],w.summary()['effort_ratio'],'peak',z[:,[3,4,5,89,90,91,92,95,96,97,98,99,100,104,107,111,112]].max(0).round(6),flush=True)
    if name:
        dest=OUT/'pilots';dest.mkdir(exist_ok=True)
        np.savez_compressed(dest/(name+'.npz'),q=q,command=u[:k],goals=y[:k],phase=phase[:k],step=z[h-1::h],lo=z.reshape(k,h,-1).min(1),hi=z.reshape(k,h,-1).max(1),
            cfg=json.dumps(asdict(c)),route=json.dumps(asdict(p)),rates=json.dumps(w.summary()),fault=fault)
if __name__=='__main__':
    pilot(Plate(**json.loads(sys.argv[2])if len(sys.argv)>2 else{}),Recipe(**json.loads(sys.argv[3])if len(sys.argv)>3 else{}),sys.argv[1])
