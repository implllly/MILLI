"""Externally driven stages. Position commands only to the two tools."""
from .fixture import *
from pathlib import Path
import sys,json,time,hashlib
OUT=Path('experiments/flexlock/stage')
def axis(a,p,name,d,k,m,force,move):
    node(p,'joint',name=name,type='slide',axis=d)
    node(a.act,'position',name=name,joint=name,kp=k,kv=1.66*math.sqrt(k*m),forcerange=(-force,force),ctrlrange=mm(move))
def stage(c):
    a=Fixture(c)
    a.connector(a.w);a.ribbon(a.w)
    b=body(a.w,'fork',[c.root-c.grip,c.bias,c.lower])
    inertia(b,.003,[0,0,-.2],3.2,5.8,.41)
    axis(a,b,'feed',[1,0,0],3000.,.004,2.1,[-5.,14.])
    axis(a,b,'rise',[0,0,1],80000.,.004,5.,[-2.,2.])
    a.box(b,'anvil',[-1.52,-2.9,-.405],[1.52,2.9,0],FINGER,ENV|CABLE|NEAR|TOOL,.82)
    u=body(b,'pincer',[0,0,c.open_gap])
    inertia(u,.001,[0,0,.2],3.1,5.8,.4)
    axis(a,u,'squeeze',[0,0,1],6500.,.001,1.8,[-.45,2.])
    a.box(u,'presser',[-1.51,-2.9,0],[1.51,2.9,.4],FINGER,ENV|CABLE|NEAR|TOOL,.82)
    rod=body(a.w,'spudger',[-1.74,0,.482])
    inertia(rod,.00081,[0,0,0],.40,5.55,.40)
    axis(a,rod,'px',[1,0,0],8500.,.00081,3.,[-4.,6.])
    axis(a,rod,'pz',[0,0,1],8500.,.00081,3.,[-.19,6.])
    a.geom(rod,'edge','capsule',TOOL,BASE|CAM|TIP|CABLE|NEAR|FINGER,.24,fromto=mm([0,-2.53,0,0,2.53,0]),size=mm([.194]))
    return a.compile()
def sequence(c,short=0.,unlock=False,closed=False,pull=.119,pressure=.155,snag=False):
    u={'feed':0.,'rise':0.,'squeeze':0.,'px':0.,'pz':0.}
    dt=.00030;n=round(dt/(c.step*1e-6));assert abs(dt-n*c.step*1.e-6)<1.e-10
    def path(name,duration,point=None,**dest):
        t=round(duration/dt);start=u.copy()
        for i in range(t):
            f=(i+1)/t;s=f*f*(3.-2.*f)
            if point is not None:
                v=point(s)
                u.update(px=v[0]+1.74,pz=v[2]-.482+.00094)
            u.update({k:start[k]+(v-start[k])*s for k,v in dest.items()})
            yield name,mm(list(u.values())),n
    def goto(name,dur,x,z):return path(name,dur,px=x+1.74,pz=z-.482+.00094)
    yield from path('grip',.018,squeeze=c.thickness-c.open_gap-pressure)
    if not closed:
        yield from goto('hook',.019,-.57,.58)
        def up(s):return orbit(-4.54+74.5*s,[-2.57,0.,-.559])
        yield from path('lift',.073,up)
        yield from path('open',.012)
        yield from goto('leave',.024,-1.65,4.46)
    at=c.travel-c.root-short
    yield from path('insert',.128,feed=at+.019)
    yield from path('rest',.012)
    if not unlock:
        yield from goto('cross',.037,3.33,5.36)
        def down(s):return orbit(c.lift+3.3-(c.lift+3.3+4.2)*s,[-2.49,0.,.843])
        v=down(0.)
        yield from goto('behind',.029,v[0],v[2])
        yield from path('close',.086,down,rise=c.preload+.009-c.lower)
        yield from path('hold',.016,rise=c.pressure-c.thickness-c.lower+.006)
        yield from goto('leave2',.042,-1.82,4.87)
    yield from path('pretest',.014,feed=at)
    yield from path('load',.015,feed=at-(1.85 if unlock else pull))
    yield from path('pull',.031)
    yield from path('unload',.012,feed=at-(1.85 if unlock else 0.))
    yield from path('ungrip',.022,squeeze=.59)
    yield from path('clear',.017,rise=-.376)
    yield from path('retract',.019,feed=at-(2.9 if unlock else 1.90))
    yield from path('terminal',.114)
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def test(id,dct={},seq={},probe=False):
    clock=time.perf_counter();c=Spec(**dct);m=stage(c);d=mj.MjData(m);mj.mj_forward(m,d)
    rows=[];steps=[];names=[];samples=[];k=np.zeros(6);nm=[m.geom(i).name for i in range(m.ngeom)]
    print('spec',c,seq,'nu',m.nu,flush=True)
    for j,(key,u,n) in enumerate(sequence(c,**seq)):
        d.ctrl[:]=u;mj.mj_step(m,d,nstep=n)
        assert not d.warning.number.any()and np.isfinite(d.qpos).all()
        v=d.body('ribbon');r=Rotation.from_matrix(v.xmat.reshape(3,3))
        names.append(key);steps.append(u.copy());samples.append(d.qpos.copy())
        f=np.zeros(12);ft=np.zeros(5)
        for i,p in enumerate(d.contact):
            mj.mj_contactForce(m,d,i,k)
            g,h=sorted(nm[i]for i in p.geom)
            if g[:5]=='crown'and h[:4]=='land':f[int(g[5:])]+=k[0]
            if g=='anvil':ft[0]+=k[0]
            if g=='presser'or h=='presser':ft[1]+=k[0]
            if g=='edge'or h=='edge':ft[2]+=k[0]
            if g=='stop'or h=='stop':ft[3]+=k[0]
            ft[4]=max(ft[4],-p.dist*1e6)
        rows.append(np.r_[d.time,np.degrees(d.joint('swing').qpos[0]),1000*v.xpos,r.as_euler('xyz',degrees=True),ft,d.actuator_force,f])
        if (j+1)%40==0 and probe:print(key,np.round(rows[-1][:14],4),int(np.sum(f>.005)),flush=True)
    k=np.array(rows);ph=np.array(names)
    for z in dict.fromkeys(names):
        a=k[ph==z];v=a[-1]
        print('%10s'%z,' '.join('%7.3f'%x for x in v[1:7]),'hold',v[8:10].round(3),'pins',sum(v[-12:]>.005),'force',a[:,13].min().round(3),'p',a[:,12].max().round(2),'edge',a[:,10].max().round(2),flush=True)
    print('elapsed',time.perf_counter()-clock,flush=True)
    if not probe:
        assert id.isalnum()
        OUT.mkdir(exist_ok=True,parents=True)
        fp=OUT/(id+'.npz')
        with fp.open('xb')as f:
            np.savez_compressed(f,commands=np.array(steps),dwell=n,sensors=k,qpos=np.stack(samples),phases=ph,final_vel=d.qvel)
        desc=dict(model=dct,sequence=seq,spec=asdict(c),version=mj.__version__,file=sha(fp),
            source={s:sha(s)for s in ['flexlock/fixture.py','flexlock/stage.py','decisions/flex247.md']})
        with (OUT/(id+'.json')).open('x')as f:json.dump(desc,f,indent=2)
if __name__=='__main__':test(sys.argv[1],*(json.loads(s)for s in sys.argv[2:]))
