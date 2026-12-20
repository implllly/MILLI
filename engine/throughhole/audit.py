"""Independent replay. Includes negative controls and physical checks at substep resolution."""
from runtime_paths import native_name
from .model import *
import ctypes as ct
import sys
def lab(n):
    if n.startswith('tail'):return int(n[4:])
    if n.startswith('grip'):return 10+int(n[-1])
    if n.startswith('nylon'):return 20
    if n.startswith('shelf'):return 30
    if n.startswith(('bearing','rib')):return 31
    if n.startswith('barrel'):return 32
    return 99
class Meter:
 def __init__(self,s):
    self.s=s
    self.labels=np.array(list(map(lab,s.names)),dtype=np.int32)
    f=self.fn=ct.CDLL(str((ROOT/native_name('observer')).absolute())).trace
    f.argtypes=[ct.c_void_p]*3+[ct.c_int,ct.c_void_p];f.restype=ct.c_int
 def interval(self,v):
    assert v.ndim==2 and v.shape[1]==32 and v.flags.c_contiguous and v.dtype==np.float64
    r=self.fn(self.s.m._address,self.s.d._address,self.labels.ctypes.data,len(v),v.ctypes.data)
    if r!=0:raise RuntimeError('solver or external loading detected: %d'%r)
def geometry(s,poses):
    """Clip every edge of each square shank against both PCB surfaces.
    A lead counts only if its entire section lies in the inscribed regular bore at both planes,
    its bevel clears the underside, and the tip visibly emerges at the assigned location.
    """
    c=s.c
    p=(poses[:,:3]*1.e3-c.at)@c.R
    R=c.R.T@Rot.from_quat(np.roll(poses[:,3:],-1,axis=1)).as_matrix()
    P=PADS*c.pitch/PITCH
    tilt=np.rad2deg(np.arccos(R[:,2,2].clip(-1.,1.)))
    floor=np.min(p[:,2,None]+np.einsum('ij,kj->ik',R[:,2,:2],np.array([[-2.54,-3.38],[-2.54,3.38],[2.54,-3.38],[2.54,3.38]])),axis=1)
    heading=np.arctan2(R[:,1,0],R[:,0,0]);idx=np.arange(6)if np.cos(heading[-1])>=0 else np.arange(5,-1,-1)
    # Unkeyed header: 180 degrees reverses six indistinguishable posts.
    bend=np.zeros((6,2))
    if c.bend:bend[c.bend-1,0]=c.bend_mm
    toe=np.c_[P+bend,np.full(6,-TAIL)]
    tip=p[:,None,:]+np.einsum('nij,kj->nki',R,toe)
    emergence=-THICK-tip[:,:,2]-.145*np.abs(R[:,2,:2]).sum(1)[:,None]
    tiltmask=tilt<1.5
    dr=np.c_[bend/TAIL,-np.ones(6)]
    axes=np.einsum('nij,kj->nki',R,dr)
    worst=np.full(6,-np.inf)
    margin=np.ones((len(p),6),bool)
    for j in square(c.width*.5):
        top=p[:,None,:]+np.einsum('nij,kj->nki',R[:,:,:2],P+j)
        for z in (LAND,-THICK):
            f=(z-top[:,:,2])/np.minimum(axes[:,:,2],-1.e-9)
            q=(top[:,:,:2]+axes[:,:,:2]*f[:,:,None])-PADS[idx]
            # Nearest facet normal, 2pi/n-periodic. Exact signed distance to most violated face.
            angle=np.arctan2(q[:,:,1],q[:,:,0]);w=2*pi/c.sides
            v=np.hypot(q[:,:,0],q[:,:,1])*np.cos(np.remainder(angle,w)-.5*w)-.5*c.diameter*np.cos(.5*w)
            worst=np.maximum(worst,v.max(0));margin&=(v<=1.e-6)&(f>=-.015)&(f<TAIL-TIP)
    sound=margin.all(0)&(emergence.min(0)>=.80)&(emergence.max(0)<=1.02)
    present=np.array(['tail%d'%i in s.names for i in range(1,7)])
    return dict(through=(sound&present).tolist(),present=present.tolist(),emergence_mm=[round(float(x),6)if ok else None for x,ok in zip(emergence.min(0),present)],
        radial_clearance_um=[round(float(-1000*x),4)if ok else None for x,ok in zip(worst,present)],
        maximum_tilt_deg=float(tilt.max()),settled_um=float(np.ptp(p,axis=0).max()*1000.),
        lower_face_mm=[float(floor.min()),float(floor.max())],pin_to_hole=(idx+1).tolist(),final_xyz=p[-1].tolist())
def grade(s,r,motion=True,carry=None):
    dt=s.m.opt.timestep;n=round(.200/dt);z=r[-n:]
    a=geometry(s,z[:,1:8])
    def peak(c,i):
        j=r[int(r[:,c].argmax())]
        return [s.names[int(x)] for x in j[i:i+2]]if j[c]>.00001 else []
    # Detect real transport from the feeder and loading, independent of phase names.
    pos=(r[:,1:4]*1.e3-s.c.at)@s.c.R
    lift=(pos[:,2]>s.c.src[2]+1.)&(r[:,16]<.0001)
    gripping=(r[:,8:10].min(1)>.005)
    x=np.flatnonzero(lift&gripping)
    if len(x):
        left,right=x[[0,-1]];hold=gripping[left:right+1]
    else:hold=np.zeros(1,bool)
    a.update(ticks=len(r),dt=dt,interference_N=float(r[:,18].max()),forbidden=peak(19,20),
        peak_all_um=float(r[:,23].max()),deepest=peak(23,24),peak_pin_um=float(r[:,22].max()),
        thrust_peak_N=float(r[:,10:16].sum(1).max()),load_min_N=float(z[:,17].min()),
        grip_peak_N=float(r[:,8:10].max()),duration_gripped_s=float((gripping&lift).sum()*dt),
        unsupported_ticks=int((~hold).sum()),pad_residual_N=float(z[:,8:10].max()),peak_iter=int(r[:,26].max()),
        vertical_lift_mm=float(pos[:,2].max()-s.c.src[2]))
    pickup=bool(len(x) and a['vertical_lift_mm']>4.)
    a['diagnostics']=dict(carry=bool(pickup and a['duration_gripped_s']>.25 and not a['unsupported_ticks']))
    a['checks']={k:bool(v)for k,v in dict(
        pickup=pickup if motion else True,
        through_all=all(a['through']),complete=all(a['present']),tilt=a['maximum_tilt_deg']<1.5,
        flush=min(a['lower_face_mm'])>=LAND-.015 and max(a['lower_face_mm'])<=LAND+.04,
        stable=len(r)>=n and a['settled_um']<12.,
        supported=a['load_min_N']>.0015,release=a['pad_residual_N']<.00001 and np.linalg.norm(s.local()[:3])>10.,
        no_incident=a['interference_N']<.001,peak_pin=a['peak_pin_um']<=12.,all_contacts=a['peak_all_um']<45.,
        load=a['thrust_peak_N']<.8,solver=a['peak_iter']<s.m.opt.iterations).items()}
    a['pass']=all(a['checks'].values());a['fails']=[k for k,v in a['checks'].items()if not v]
    return a
def replay(tag,record=True):
    path=OUT/tag;meta=json.loads((path/'info.json').read_text());fp=path/'trace.npz'
    assert hashlib.sha256(fp.read_bytes()).hexdigest()==meta['trace']
    s=Station(Config(**meta['model']));m=s.m;d=s.d
    assert hashlib.sha256(s.xml.encode()).hexdigest()==meta['model_sha']
    met=Meter(s);z=np.load(fp);U=z['commands'];Q=z['qpos']
    r=np.zeros((meta['steps'],32),np.float64);h=round(meta['dt']/m.opt.timestep)
    assert len(Q)==len(U)+1 and len(r)==h*len(U)
    np.testing.assert_array_equal(Q[0],d.qpos)
    err=0.
    for i,t in enumerate(U):
        d.ctrl[s.active]=t
        met.interval(r[i*h:(i+1)*h])
        err=max(err,float(np.abs(d.qpos-Q[i+1]).max()))
    assert err==0.
    a=grade(s,r)
    a.update(tag=tag,replay_error=err,source_sha256=meta['trace'],
        scorer=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),observer=hashlib.sha256((ROOT/native_name('observer')).read_bytes()).hexdigest())
    if record:
        with (path/'meter.npz').open('xb')as f:np.savez_compressed(f,ticks=r[:,:28])
        with (path/'audit.json').open('x')as f:json.dump(a,f,indent=2,allow_nan=False)
    print(tag,a['ticks'],a['pass'],sum(a['through']),a['forbidden'],a['fails'],a['peak_pin_um'],a['radial_clearance_um'],flush=True)
    return a
if __name__=='__main__':
    for tag in sys.argv[1:]:replay(tag)
