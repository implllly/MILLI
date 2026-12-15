"""Instrumented AC-One reference runs. Keep the commissioning simulator pinned.
The same 16 joint commands can run through Harness. No constraint or force is applied to the seal.
"""
from .cycle import *
from .examine import target
URDF=Path('assets/acone/acone.urdf')
def rate_sources():
    return dict(sources(),**{f:sha(f)for f in [str(URDF),'pistongland/production.py','pistongland/examine.py',
          'pistongland/measure.cpp',str(OUT/'measure.so')]})
def validate(m):
    lim=[x.find('limit').attrib for x in ET.parse(URDF).getroot().iter('joint')if x.find('limit')is not None]
    assert len(lim)==16
    velo=np.array([float(k['velocity'])for k in lim]);eff=np.array([float(k['effort'])for k in lim])
    np.testing.assert_array_equal(velo,[5.5]*3+[20.]*3+[.053]*2+[5.5]*3+[20.]*3+[.053]*2)
    np.testing.assert_array_equal(eff,([27.]*3+[7.]*3+[300.]*2)*2)
    assert np.all(m.jnt_range[:16,0]>=[float(k['lower'])for k in lim])and np.all(m.jnt_range[:16,1]<=[float(k['upper'])for k in lim])
    assert m.actuator_forcelimited.all()and np.all(np.abs(m.actuator_forcerange)<=eff[:,None])
    assert np.array_equal(m.actuator_trnid[:,0],np.arange(16))
class Production(Machine):
    def __init__(self,c):
        super().__init__(c);validate(self.m);w=self.meter
        w.dll=OUT/'measure.so'
        fn=ct.CDLL(str(w.dll.resolve())).simulate
        fn.argtypes=w.fn.argtypes;fn.restype=w.fn.restype
        w.fn=fn
    def boundary(self):
        d=self.d
        return np.r_[d.qpos[:16],d.qvel[:16]]
def limit_check(m):
    return bool(m[86]<=1. and m[87]<=.053 and m[88]<=1.+1.e-9 and m[95]<1.e-8)
def standard(**kw):return replace(Route(approach=1.27),**kw)
POSES={'far':(68.,120.,206.,-65.),'rear':(57.,-40.,155.,64.),'side':(57.,100.,180.,-28.)}
def tape(x,p,inspect=None):
    cmd,pts,k=plan_arms(x,p)
    if not inspect:return cmd,pts,k
    assert p.stop=='full'and p.retract
    # From the parked position a smooth stretch of the left arm changes only the OEM wrist viewpoint.
    now=x.desired(x.c.home)
    after=np.r_[target(x,*POSES[inspect]),now[8:]]
    weight=np.linspace(0.,1.,1151)[1:]
    u0=np.r_[np.zeros(80),weight,np.ones(222),1.-weight,np.zeros(263)]
    u0=u0**3*(10.+u0*(6.*u0-15.))
    sequence=np.add(now,(after-now)*u0[:,None])
    observation=inertial(x,sequence,p)
    assert np.max(abs(cmd[-1]-observation[0]))<.0001
    labels=np.repeat(['to_side','inspect_side','leave_side','park'],[1230,222,1150,263])
    extra=np.full((len(labels),8),np.nan) # this section is generated in joint space
    return np.concatenate([cmd,observation]),np.concatenate([pts,extra]),np.concatenate([k,labels])
def run(key,seal=None,route=None,viewpoint=None,meta=None):
    assert key.isalnum();src=rate_sources()
    t=perf_counter();c=Cell(**(seal or{}));p=standard(**(route or{}))
    x=Production(c);d=x.d;m=x.m;w=x.meter;n=round(.001/c.dt)
    assert abs(c.dt*n-.001)<1.e-10
    dest=STORE/key;dest.mkdir(exist_ok=False,parents=True)
    cfg=dict(name=key,design=asdict(c),program=asdict(p),inspection=viewpoint,source=src,model=digest(x.xml.encode()),
             engine=mj.__version__,dwell=n,compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu],meta=meta)
    try:
        ctrl,aim,labels=tape(x,p,viewpoint)
        lo,hi=m.actuator_ctrlrange.T
        assert np.all((ctrl>=lo)&(ctrl<=hi)) and np.all(ctrl[:,[6,14]]==ctrl[:,[7,15]])
    except (ValueError,ArithmeticError)as e:
        cfg.update(plan_error=str(e));(dest/'config.json').write_text(json.dumps(cfg,indent=2))
        print(key,'plan_error',e,flush=True);return
    nt=len(ctrl);cfg['planned']=nt
    (dest/'config.json').write_text(json.dumps(cfg,indent=2))
    print('start',key,n,nt,round(perf_counter()-t,2),flush=True)
    t1=perf_counter();raw=np.empty((n*nt,w.width));q=np.empty((nt,m.nq));v=np.empty((nt,m.nv))
    for i,cmd in enumerate(ctrl):
        d.ctrl[:]=cmd;r=raw[i*n:(i+1)*n];w.advance(d,r)
        q[i]=d.qpos;v[i]=d.qvel;fault=stop(r)
        if fault or i%1000==999 or i+1==nt:
            print(key,i,labels[i],round(perf_counter()-t1,2),state(x,r[-1]),fault,flush=True)
            if fault:break
    steps=i+1;raw=raw[:steps*n];elapsed=perf_counter()
    mask=mj.mjtState.mjSTATE_INTEGRATION
    last=np.empty(mj.mj_stateSize(m,mask));mj.mj_getState(m,d,last,mask)
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()
    np.savez_compressed(dest/'trace.npz',qpos=q[:steps],qvel=v[:steps],phases=labels[:steps],targets=aim[:steps],
             commands=ctrl[:steps],last=last,dwell=n)
    save_observer(dest/'witness.npz',raw);maximum=np.max(raw,axis=0)
    assert src==rate_sources()
    info=dict(finished=steps==nt,steps=steps,ticks=len(raw),elapsed=d.time,wall=elapsed-t,solve=elapsed-t1,
           trace=sha(dest/'trace.npz'),config=sha(dest/'config.json'),witness=sha(dest/'witness.npz'),
           raw=digest(raw.data),states=digest(q[:steps].data),control=digest(ctrl[:steps].data),fault=fault,
           rate_ok=limit_check(maximum),rates=maximum[[86,87,88,95]].tolist())
    (dest/'summary.json').write_text(json.dumps(info,indent=2))
    print('done',key,fault,steps,steps*n,round(elapsed-t,2),info['rates'],info['rate_ok'],flush=True)
if __name__=='__main__':run(sys.argv[1],**(json.loads(sys.argv[2])if len(sys.argv)>2 else {}))
