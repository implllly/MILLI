"""All-tick checks for the M-key component stand and robot. Requires no controller annotations."""
from runtime_paths import native_name
from .gauge import OUT,gauge,Design,Motion,path,controls,np,mj,Rot,SLOT,sys,Path,json,hashlib,perf_counter,PINS
import ctypes as ct
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
INDEX={n:i+1 for i,(n,y,s)in enumerate(PINS)}
def classify(n):
    if n.startswith(('point','pad'))and n[-2:].isdigit():return INDEX.get(int(n[-2:]),-1)
    if n in ('edge00','edge01','edge10','edge11'):return 81+2*int(n[-2])+int(n[-1])
    if n.startswith('nest'):return 96
    return {'spine':91,'boss':92,'axle':97,'shoe_contact':93,'post':94,'pusher':95}.get(n,0)
class Watch:
    width=112
    def __init__(self,m,c,global_frame=False):
        self.m=m;self.c=c;self.frame=global_frame
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.code=np.array([classify(k)for k in self.names],np.int32)
        def addr(n):return int(m.joint(n).qposadr[0])
        self.pos=np.array([addr(n)for n in ('free_card','turn','leaf_cam')]+[addr('leaf%02d'%n)if n!=c.missing else -1 for n,*_ in PINS],np.int32)
        assert self.pos.shape==(70,)
        self.lib=OUT.parent/native_name('watch')
        self.fn=ct.CDLL(str(self.lib.resolve())).collect
        self.fn.argtypes=[ct.c_void_p]*4+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
    def advance(self,d,v):
        assert v.flags['C_CONTIGUOUS'] and v.shape==(len(v),self.width)and v.dtype==np.float64 and len(v)>0
        k=self.fn(self.m._address,d._address,self.code.ctypes.data,self.pos.ctypes.data,len(v),self.width,v.ctypes.data)
        if k or d.warning.number.any():raise RuntimeError((k,d.warning.number.tolist()))
def measures(w,r):
    assert np.isfinite(r).all() and r.ndim==2 and r.shape[1]==w.width and len(r)>0
    m,c=w.m,w.c;dt=m.opt.timestep
    np.testing.assert_allclose(r[:,0],dt*np.arange(len(r)),rtol=0.,atol=1.e-8)
    n=min(round(.100/dt),len(r))
    xyz=r[:,1:4]*1.e3
    rot=Rot.from_quat(np.roll(r[:,4:8],-1,axis=1)).as_matrix()
    if w.frame:xyz=(xyz-c.at)@c.R;rot=c.R.T@rot
    pitch=np.degrees(np.arcsin(-rot[:,2,0].clip(-1.,1.)))
    rawturn=np.degrees(r[:,8]);end=slice(-n,None)
    ang=np.abs(Rot.from_matrix(rot[end]).as_euler('xyz',degrees=True))
    rear=xyz-80.*rot[:,:,0]
    err=np.linalg.norm(rear[:,:2]-c.pivot[:2],axis=1)
    bearing=r[:,14]>.008
    touches=r[:,36:103];hold=r[:,10:14].min(1);grip=hold>.005
    zlift=xyz[:,2]-xyz[0,2]
    def first(condition):
        ix=np.flatnonzero(condition);return int(ix[0])if len(ix)else len(r)
    up=first((zlift>2.)&grip)
    enter=first((xyz[:,0]>=-2.81)&(np.abs(xyz[:,1])<2.))
    lower=touches[:,[i for i,(_,y,s)in enumerate(PINS)if s<0]]
    # Select the approach that ends in the occupied slot. Early approaches
    # still contribute to all collision, load and electrical checks.
    ticks=np.arange(len(r))
    outside=np.flatnonzero(xyz[:,0]<-2.81)
    start=max(up,int(outside[-1]) if len(outside) else 0)
    slot=first((ticks>start)&(xyz[:,0]>=-2.81)&(np.abs(xyz[:,1])<2.))
    engaged=first((ticks>slot)&(pitch>=18.)&(xyz[:,0]>=-.765)&((lower>.005).sum(1)>=28))
    flat=first((ticks>engaged)&bearing&(np.abs(pitch)<.25)&(xyz[:,0]>=-.21)&(touches.min(1)>.010))
    turn=first((ticks>flat)&(rawturn>4.)&(np.r_[0.,rawturn[:-1]]<=4.))
    locked=first((ticks>turn)&(rawturn>106.)&(r[:,16]>.02)&bearing)
    gend=locked+1 if locked<len(r) else flat+1
    gap=float((~grip[up:gend]).sum()*dt*1000.)if up<len(r)and up<gend else None
    minimum=touches[end].min(0)
    first_pitch=float(pitch[enter])if enter<len(r)else None
    def pair(j):
        row=r[r[:,j].argmax()]
        return [w.names[int(g)]for g in row[j+1:j+3]]if row[j]>1.e-8 else []
    time=lambda k:k*dt if k<len(r)else None
    v=dict(ticks=len(r),dt=dt,pick_time_s=time(up),slot_entry_s=time(slot),key_entry_s=time(enter),inclined_s=time(engaged),support_s=time(flat),
        turn_s=time(turn),lock_s=time(locked),first_pitch_deg=first_pitch,max_pitch_deg=pitch.max(),
        transport_gap_ms=gap,lift_mm=zlift.max(),over_key_mm=xyz[:,0].max(),
        terminal_xyz_mm=xyz[-1].tolist(),trailing_xyz_mm=rear[-1].tolist(),tail_error_mm=err[end].max(),tip_angle_deg=ang.max(0).tolist(),
        up_after_release_deg=pitch[end].max(),turn_deg=rawturn[-1],retainer_force_N=r[end,16].min(),
        min_boss_N=r[end,14].min(),peak_boss_N=r[:,14].max(),cam_travel_mm=r[end,9].max()*1.e3,post_peak_N=r[:,17].max(),
        axle_peak_N=r[:,15].max(),key_peak_N=r[:,18].max(),housing_N=r[:,19].max(),peak_pad_N=r[:,10:14].max(),
        mispair_N=r[:,20].max(),dielectric_peak_N=r[:,21].max(),dielectric_end_N=r[end,21].max(),last_grip_N=r[end,10:14].max(),
        unintended_N=r[:,22].max(),wrong_pair=pair(22),overlap_um=r[:,25].max(),overlap_pair=pair(25),signal_um=r[:,28].max(),
        overlap_fixed_um=r[:,35].max(),solver=r[:,29].max(),max_ncon=r[:,30].max(),end_min_N=minimum.tolist(),
        contacts=int(np.count_nonzero(minimum>.010)),missing=[n for p,(n,y,s)in zip(minimum,PINS)if p<=.010],
        maximum_spring_mm=r[:,103].max()*1.e3,minimum_spring_mm=-r[:,104].max()*1.e3,saturated_steps=int(sum(r[:,106]>=.99999)),
        tip_drift_um=np.ptp(xyz[end],axis=0).max()*1000.,tail_drift_um=np.ptp(rear[end],axis=0).max()*1000.)
    ok=dict(
        feed=abs(rawturn[0])<1. and length(xyz[0]-c.source)<.15 and r[:max(1,min(up,len(r))),34].max()>.01,
        pickup=up<slot<len(r),
        carry=up<enter<len(r)and (enter-up)*dt>=.09 and gap==0.,
        angle=first_pitch is not None and 20.<=first_pitch<=30.,
        order=slot<engaged<flat<turn<locked<len(r),
        key=max(v['axle_peak_N'],v['key_peak_N'])<.7,
        alignment=ang.max()<=.25 and abs(xyz[end,1]).max()<=.085 and abs(xyz[end,2]-SLOT).max()<=.085,
        depth=xyz[end,0].min()>=-.21 and xyz[end,0].max()<=.025 and v['tail_error_mm']<=.25,
        cam=rawturn[end].min()>=106. and rawturn[end].max()<=112. and .005<v['post_peak_N']<2.,
        support=v['min_boss_N']>.008 and v['retainer_force_N']>.02,
        contacts=v['contacts']==67 and v['mispair_N']<.001 and v['dielectric_end_N']<.001,
        released=v['last_grip_N']<.0001 and r[end,17].max()<.0001,
        steady=len(r)>=round(.1/dt)and max(v['tip_drift_um'],v['tail_drift_um'])<=15.,
        loads=v['housing_N']<8. and v['peak_pad_N']<9. and v['unintended_N']<.001 and v['maximum_spring_mm']<=.49 and v['minimum_spring_mm']>=-.09,
        numeric=v['overlap_um']<25. and v['signal_um']<12. and v['solver']<m.opt.iterations)
    v['diagnostics']={k:bool(ok.pop(k)) for k in ('carry','angle')}
    v.update(checks={k:bool(a)for k,a in ok.items()},failed=[k for k,a in ok.items()if not a],passed=all(ok.values()))
    return v
def length(v):return np.linalg.norm(v)
def audit(tag):
    x=OUT/tag;cfile=x/'config.json';f=x/'sample.npz';cfg=json.loads(cfile.read_text())
    for k,h in cfg['code'].items():assert h==sha(Path('edgekey')/k)
    c=Design(**cfg['model']);p=Motion(**cfg['motion'])
    a=gauge(c);d=mj.MjData(a);w=Watch(a,c)
    n=round(p.dt/a.opt.timestep)
    with np.load(f)as z:
        u=z['u'];q=z['q'];last=z['final']
    assert len(u)==len(q)
    raw=np.empty((len(u)*n,w.width))
    cfg0=perf_counter()
    for j,t in enumerate(u):
        d.ctrl[:]=t;w.advance(d,raw[j*n:(j+1)*n])
        if not np.array_equal(d.qpos,q[j]):raise ValueError(('state',j,np.abs(d.qpos-q[j]).max()))
    np.testing.assert_array_equal(d.qvel,last)
    v=measures(w,raw)
    print(tag,v['passed'],v['failed'],v['contacts'],np.round([v[k]for k in ('min_boss_N','retainer_force_N','post_peak_N','housing_N','overlap_um','signal_um','up_after_release_deg')],5),v['wrong_pair'],flush=True)
    out=x/'witness.npz'
    with out.open('xb')as t:np.savez_compressed(t,raw=raw)
    v.update(id=tag,sample=sha(f),witness=sha(out),config=sha(cfile),audit_code=sha(__file__),
            observer=sha(w.lib),replayed=len(u),state_error=0.,wall=perf_counter()-cfg0)
    with (x/'grade.json').open('x')as h:json.dump(v,h,allow_nan=False,indent=2)
if __name__=='__main__':
    for tag in sys.argv[1:]:audit(tag)
