"""All-step checks. The proof load measures the force applied by jaws, not the servo command."""
from runtime_paths import native_name
from .stage import *
import ctypes as ct
from pathlib import Path
class Observer:
 def __init__(self,m,c,axis=(1.,0.,0.),jaws=('anvil','presser')):
    self.m=m;self.c=c;self.names=[m.geom(i).name for i in range(m.ngeom)]
    def label(s):
        if (s.startswith('crown')or s.startswith('land'))and s[-2:].isnumeric():return 1+int(s[-2:])
        return {'stop':31,'cam':32,jaws[0]:41,jaws[1]:42}.get(s,0)
    self.code=np.array([label(s) for s in self.names],np.int32)
    self.axis=np.ascontiguousarray(axis,dtype=np.float64)
    assert self.axis.shape==(3,) and abs(np.linalg.norm(self.axis)-1.)<1.e-8
    self.fn=ct.CDLL(str((OUT.parent/native_name('watch')).resolve())).witness
    self.fn.argtypes=[ct.c_void_p]*3+[ct.c_int,ct.c_void_p]+[ct.c_int]*4+[ct.c_void_p]
    self.fn.restype=ct.c_int
    self.address=[m.joint(k).qposadr[0]for k in ('freeFFC','swing','bend0')]
 def advance(self,d,v):
    assert v.ndim==2 and v.flags['C_CONTIGUOUS'] and v.shape[1]==52 and v.dtype==np.float64 and len(v)>0
    rt=self.fn(self.m._address,d._address,self.code.ctypes.data,len(v),v.ctypes.data,*self.address,self.c.beams,self.axis.ctypes.data)
    if rt or d.warning.number.any():raise ValueError((rt,d.warning.number))
def runlong(values):
    ix=np.flatnonzero(values)
    if not len(ix):return 0
    return max(map(len,np.split(ix,np.flatnonzero(np.diff(ix)>1)+1)))
def grade(w,r,R=None,x=None):
    c=w.c;dt=w.m.opt.timestep;n=round(.1/dt)
    assert np.isfinite(r).all()and r.ndim==2 and r.shape[1]==52 and len(r)
    np.testing.assert_allclose(r[:,0],dt*np.arange(len(r)),rtol=0.,atol=1.e-8)
    R=np.eye(3)if R is None else np.asarray(R)
    x=np.zeros(3)if x is None else np.asarray(x)
    xyz=(1000*r[:,1:4]-x)@R
    rot=R.T@Rotation.from_quat(np.roll(r[:,4:8],-1,axis=1)).as_matrix()
    theta=Rotation.from_matrix(rot).magnitude()*180/np.pi
    lid=np.degrees(r[:,8])
    half=c.width*.5
    edge=xyz[:,0,None]+np.array([-half,half])*rot[:,0,1,None]
    gaps=c.travel-edge
    y=np.abs(xyz[:,1])
    z=r[-n:];pins=r[:,32:44]
    # Require an observable sequence of lift, horizontal entry, closure and loaded retention.
    entry=(xyz[:,0]>.1)&(xyz[:,0]<c.travel-.16)
    pushed=(np.abs(gaps).max(axis=1)<.09)&(lid>75.)
    closed=(abs(lid)<3.)
    ok=np.min(pins,axis=1)>.005
    grip=(r[:,22:24].min(1)>.01)
    ready=closed&ok&grip
    proof=(-r[:,24]>=.2)&grip
    def peak(j):
        k=r[:,j].argmax()
        return [w.names[int(id)]for id in r[k,j+1:j+3]]if r[k,j]>.00000001 else []
    # An earlier approach may have been abandoned. Only a pull following the
    # final insertion can certify the cable that is still in the connector.
    outside=np.flatnonzero(xyz[:,0]<=.1)
    start=int(outside[-1]) if len(outside) else 0
    ticks=np.arange(len(r))
    lift=np.flatnonzero((lid>75.)&(ticks<=start))
    entry_idx=np.flatnonzero(entry&(ticks>start))
    pos=np.flatnonzero(pushed&(ticks>start))
    longest=runlong(proof)*dt
    loaded=runlong(ready&proof&(ticks>pos[0])) if len(pos) else 0
    total=loaded*dt
    lo=int(entry_idx[0])if len(entry_idx)else 0
    hi=int(pos[0])+1 if len(pos)else len(r)
    move=(rot[lo:hi,2,0])if hi>lo else np.array([1.])
    misalignment=float(np.degrees(np.arcsin(abs(move).max().clip(0.,1.))))
    terminal=xyz[-n:];tip=gaps[-n:]
    report=dict(ticks=len(r),dt=dt,
        open_deg=float(max(lid)),closed_deg=float(np.max(abs(lid[-n:]))),
        depth_mm=terminal[-1,0],corners_mm=(c.travel-tip[-1]).tolist(),
        lateral_mm=y[-n:].max(),angle_deg=theta[-n:].max(),parallel_deg=misalignment,
        max_feed_mm=xyz[:,0].max(),backslide_mm=xyz[:,0].max()-xyz[-1,0],
        min_contact_N=z[:,32:44].min(0).tolist(),contacts=int(sum(z[:,32:44].min(0)>.005)),
        stationary_um=1.e3*np.ptp(terminal,axis=0).max(),wrong_N=r[:,14].max(),substrate_N=r[:,15].max(),
        lift_N=r[lid<75.,19].max(initial=0.),peak_lid_N=r[:,19].max(),cam_min_N=z[:,20].min(),
        pull_ms=longest*1000.,loaded_ms=total*1000.,pull_peak_N=(-r[:,24]).max(),stop_N=r[:,21].max(),
        peak_hold_N=r[:,22:24].max(),last_jaw_N=z[:,22:24].max(),off_clearance_N=z[:,19].max(),
        bend_deg=np.degrees(max(r[:,9])),twist_deg=np.degrees(max(r[:,10])),
        fingers_wrong_N=r[:,25].max(),tool_collision_N=r[:,16].max(),tool_pair=peak(16),
        obstruction_N=r[:,26].max(),obstruction_pair=peak(26),flex_pinch_N=r[:,30].max(),
        inverted_touch_N=r[:,31].max(),noncam_N=r[:,46].max(),guide_N=r[:,29].max(),
        preclosure_N=r[entry,29].max(initial=0.),peak_um=r[:,11].max(),pair=peak(11),crowns_um=r[:,47].max(),iterations=r[:,50].max())
    checks=dict(start=abs(lid[0])<3. and xyz[0,0]<-2.,
        open=len(lift)>0 and len(entry_idx)>0 and lift[0]<entry_idx[0],
        level=misalignment<1.0,
        depth=len(pos)>0 and abs(tip).max()<.09 and y[-n:].max()<.065 and theta[-n:].max()<1.5,
        locked=closed[-n:].all()and z[:,20].min()>.005,
        correct=ok[-n:].all()and r[:,14].max()<.001 and r[:,15].max()<.001,
        proof=loaded>=int(np.ceil(.020/dt-1.e-7)),
        release=z[:,22:24].max()<.0001 and z[:,19].max()<.0001,
        stable=len(r)>=n and report['stationary_um']<15.,
        tools=r[:,[16,25,26,30,31,44]].max()<.001,
        flex=report['bend_deg']<28. and report['twist_deg']<25.,
        numeric=r[:,11].max()<=20. and r[:,47].max()<8. and r[:,50].max()<w.m.opt.iterations)
    report['checks']={k:bool(v)for k,v in checks.items()}
    report.update(passed=all(report['checks'].values()),failed=[k for k,v in checks.items()if not v])
    return report
def replay(tag):
    f=OUT/(tag+'.npz');meta=OUT/(tag+'.json');desc=json.loads(meta.read_text())
    for src,h in desc['source'].items():assert sha(src)==h
    assert sha(f)==desc['file']and desc['version']==mj.__version__
    c=Spec(**desc['model']);assert asdict(c)==desc['spec']
    m=stage(c);d=mj.MjData(m);w=Observer(m,c);mj.mj_forward(m,d)
    a=np.load(f);n=a['dwell'].item();u=a['commands'];q=a['qpos']
    assert (m.nu==5 and not m.neq and all(m.actuator_ctrllimited)and (u>=m.actuator_ctrlrange[:,0]).all()and (u<=m.actuator_ctrlrange[:,1]).all())
    log=np.zeros((len(q)*n,52));index=0
    for cmd,pose in zip(u,q):
        d.ctrl[:]=cmd
        w.advance(d,log[index:index+n]);index+=n
        np.testing.assert_array_equal(d.qpos,pose)
    np.testing.assert_array_equal(d.qvel,a['final_vel'])
    result=grade(w,log)
    fp=OUT/(tag+'-witness.npz')
    with fp.open('xb')as h:np.savez_compressed(h,sensors=log)
    result.update(id=tag,data=sha(f),config=sha(meta),observation=sha(fp),engine=mj.__version__,nq=m.nq,nv=m.nv,
                  observer={d:sha(d)for d in ('flexlock/audit.py','flexlock/watch.c')})
    with (OUT/(tag+'-audit.json')).open('x')as h:json.dump(result,h,indent=2)
    print(tag,result['passed'],result['failed'],result['contacts'],*(round(result[k],4)for k in ['depth_mm','peak_um','loaded_ms','angle_deg','stationary_um']),flush=True)
if __name__=='__main__':
    for tag in sys.argv[1:]:replay(tag)
