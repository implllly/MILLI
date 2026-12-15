"""Transport and contact referencing. Feed a free workpiece by actuating the two mounted grippers."""
from .meter import *
from edgekey.dynamics import inertial
@dataclass(frozen=True)
class Recipe:
    dt:float=.001
    smooth:float=.007
    lag:float=1.
    mass:float=1.
    mode:str='inspect'
    bite:float=1.44
    height:float=41.
    pick:tuple=(.0,.0,.0,.0)
    hover:tuple=(.0,.0,.0,.0)
    start:tuple=(.0,.0,.0,.0)
    align:tuple=(.0,.0,.0,.0)
    land:float=.04
    dwell:float=.115
    settle:float=.245
    speed:float=1.
    stroke:float=1.25
    measured:tuple=(0,1,2)
    peck:float=.138
    def ramp(self,t):
        N=round(1000.*t)
        for j in range(1,N+1):
            a=j/N
            yield a*a*a*(10.+a*(6.*a-15.))
def phases(c,p):
    assert p.mode in ('lift','hover','first','held','seat','inspect')
    g=c.stock+[.0,.0,c.thick*.5]+p.pick[:3]
    z=c.target+[0.,0.,p.height]
    h=z+np.asarray(p.hover[:3])
    last=np.r_[c.home,.0]
    def m(k,t,a=None,b=None,gap=None,spin=None):
        nonlocal last
        x=last.copy();u=x.copy()
        if a is not None:u[:3]=a
        if b is not None:u[4:7]=b
        if gap is not None:u[3]=gap
        if spin is not None:u[8]=spin
        for f in p.ramp(t):
            y=x+f*(u-x)
            yield k,y
        last=y
    yield from m('rest',.092)
    yield from m('select',.447,g,spin=p.pick[3])
    yield from m('approach',.245,gap=c.waist+1.42)
    yield from m('feel',.116,gap=c.waist+.72)
    yield from m('grip',.222,gap=c.waist+.63-p.bite)
    yield from m('loaded',.088)
    yield from m('lift',.468,g+[0.,0.,h[2]-g[2]])
    if p.mode=='lift':
        yield from m('float',.285);return
    yield from m('travel',.849,h,spin=p.hover[3])
    yield from m('above',.095)
    if p.mode=='hover':return
    hi=c.target+[0.,0.,c.heights[0]+1.5]+p.start[:3]
    lo=c.target+[0.,0.,c.heights[1]+1.5]+p.align[:3]
    yield from m('present',.421,hi,spin=p.start[3])
    yield from m('leader',.434/p.speed,lo,spin=p.align[3])
    if p.mode=='first':
        yield from m('standby',.289);return
    land=c.target+[0.,0.,p.land]+p.align[:3]
    yield from m('guide',.563/p.speed,land+[.0,.0,.515])
    yield from m('land',.223/p.speed,land)
    yield from m('observe',p.dwell)
    if p.mode=='held':return
    yield from m('relax',.224,gap=c.waist+.701)
    yield from m('open',.236,gap=31.2)
    yield from m('clear',.435,land+[0.,0.,35.])
    yield from m('withdraw',.829,c.home[:3],gap=c.home[3],spin=0.)
    yield from m('settle',p.settle)
    if p.mode=='seat':return
    for j,n in enumerate(p.measured):
        xyz=c.touch[n];upper=xyz+[0.,0.,20.]
        yield from m('locate'+str(j),.631 if not j else .198 if abs(n-p.measured[j-1])==1 and max(n,p.measured[j-1])==1 else .653,b=upper)
        yield from m('lower'+str(j),.338,b=xyz+[0.,0.,.685])
        yield from m('touch'+str(j),.275,b=xyz-[0.,0.,p.stroke])
        yield from m('sample'+str(j),p.peck)
        yield from m('back'+str(j),.229,b=xyz+[0.,0.,.685])
        yield from m('raise'+str(j),.364,b=upper)
    yield from m('return',.661,b=c.home[4:7])
    yield from m('end',.276)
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
    n=i+1;v=z[:n*h]
    t=w.summary();print('end',n,'fault',e,'rates',t['speed_ratio'],t['effort_ratio'],'overlap_um',v[:,52].max()*1.e6,
        'peak',name(x,v,55),'metrics',v.max(0).round(5).tolist(),flush=True)
    dest=OUT/'pilots';dest.mkdir(exist_ok=True);out=dest/(k+'.npz')
    if k!='-':
        assert not out.exists()
        np.savez_compressed(out,q=q[:n],commands=u[:n],targets=y[:n],phases=ph[:n],step=v[h-1::h],lo=v.reshape(n,h,-1).min(1),hi=v.reshape(n,h,-1).max(1),
            design=json.dumps(asdict(c)),recipe=json.dumps(asdict(p)),rates=json.dumps(t),fault=e)
if __name__=='__main__':pilot(sys.argv[1],Nest(**json.loads(sys.argv[2])),Recipe(**json.loads(sys.argv[3])))
