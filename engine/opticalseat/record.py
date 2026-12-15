"""Record all contacts and actual AC-One limit peaks without writing control forces."""
from .route import *
from metrology import acone as ac
from spindlering.drive import save_observer,read_observer
import ctypes as ct
STORE=OUT/'runs'
def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as f:
        while chunk:=f.read(1048576):h.update(chunk)
    return h.hexdigest()
def digest(u):return hashlib.sha256(u).hexdigest()
def sources():
    files=['opticalseat/'+v for v in ('cell.py','reach.py','shape.py','route.py','record.py','build.sh','instrument.c')]
    files+=['metrology/acone.h','metrology/acone.py','edgekey/dynamics.py','pistongland/model.py','pistongland/arm.py',
          'springwire/layout.py','usbbay/station.py','precisionbench/servo.py',str(OUT/'meter.so'),str(ac.URDF)]
    return {k:sha(k)for k in files}
class Meter:
    width=96
    def __init__(self,a):
        self.a=a;self.m=m=a.m
        names=('barrel','lens','collar','edge0','edge1','chuck0','chuck1')
        self.ids=np.array([m.body(n).id for n in names]+[m.geom('seat0').id],np.int32)
        assert all(m.geom('seat'+str(j)).id==j+self.ids[-1]for j in range(3))
        assert list(m.jnt_qposadr)==[*range(16),16,23]and list(m.jnt_dofadr)==[*range(16),16,22]
        assert m.geom('glass').contype[0]==LENS and not m.neq and not m.ntendon
        self.rates=np.zeros(81);fn=self.fn=ct.CDLL(str((OUT/'meter.so').resolve())).evaluate
        ptr=ct.c_void_p;fn.restype=ct.c_int;fn.argtypes=[ptr,ptr,ptr,ct.c_int,ct.c_int,ptr,ptr]
        self.q=[]
    def advance(self,d,z):
        if d.time==0.:self.rates.fill(0.);self.q=[];self.at=[]
        if z.ndim!=2 or z.shape[1]!=self.width or z.dtype!=np.float64 or not z.flags.c_contiguous:raise ValueError('meter buffer')
        t=self.fn(self.m._address,d._address,self.ids.ctypes.data,len(z),self.width,z.ctypes.data,self.rates.ctypes.data)
        if t:raise ArithmeticError('optical meter '+str(t))
        self.q.append(d.qpos[:16].copy());self.at.append(int(self.rates[0]))
    def summary(self):return ac.summary(self.rates,self.m)
def stop(z):
    if not np.isfinite(z).all()or np.any(z[:,94:]):return 'integration'
    for j,b,k in ((80,.00038,'penetration'),(73,6.,'obstruction'),(83,22.,'overload'),(85,27.,'ring_load'),
          (27,2.4,'lens_speed'),(29,3.3,'collar_speed'),(28,113.,'lens_spin'),(30,161.,'spin')):
        if z[:,j].max()>b:return k
    if z[:,33:35].min()<.03:return 'drop'
    return ''
def line(z):
    r=z[-1];s=np.r_[r[4:7],r[10:13]]*1.e3
    return ' '.join([' '.join('%.4f'%t for t in s),str(round(np.degrees(r[17]),2)),
       'N',' '.join('%.5f'%t for t in r[[40,42,49,50,56,58,63,73]]),
       'max',' '.join('%.5f'%t for t in z[:,[81,83,85]].max(0))])
def save_run(key,a,p,U,side=None):
    path=STORE/key;path.mkdir(exist_ok=False,parents=True)
    src=sources()
    c=a.c;m=a.m;d=a.d;w=Meter(a)
    u,targets,labels=U
    t0=perf_counter();t=d.time;assert t==0. and d.ncon==0
    n=len(u);h=round(.001/c.dt);assert n<=15000 and abs(c.dt*h-.001)<1.e-11
    cfg=dict(key=key,source=src,meta=side,design=asdict(c),program=asdict(p),engine=mj.__version__,planned=n,
           dwell=h,model=digest(a.xml.encode()),compiled=[m.nq,m.nv,m.ngeom,m.nmeshface,m.neq,m.ntendon,m.nu])
    (path/'config.json').write_text(json.dumps(cfg,indent=2))
    raw=np.empty((n*h,w.width));qs=np.empty((n,m.nq));vs=np.empty((n,m.nv))
    for j,y in enumerate(u):
        d.ctrl[:]=y;z=raw[j*h:(j+1)*h];w.advance(d,z);qs[j]=d.qpos;vs[j]=d.qvel
        fault=stop(z)
        if fault or j+1==n or j%1000==999 or labels[j]!=labels[j+1]:
            print(key,j+1,labels[j],round(perf_counter()-t0,2),line(z),fault,flush=True)
            if fault:break
    end=perf_counter();n=j+1;raw=raw[:n*h]
    assert not d.xfrc_applied.any()and not d.qfrc_applied.any()and src==sources()
    flag=mj.mjtState.mjSTATE_INTEGRATION
    last=np.empty(mj.mj_stateSize(m,flag));mj.mj_getState(m,d,last,flag)
    rates=w.summary()
    np.savez_compressed(path/'trace.npz',commands=u[:n],qpos=qs[:n],qvel=vs[:n],targets=targets[:n],
                  phases=labels[:n],dwell=h,last=last,peaks=w.rates)
    save_observer(path/'witness.npz',raw)
    hi=raw.max(0);low=raw.min(0);tail=raw[-round(.15/c.dt):]
    g=dict(key=key,steps=n,ticks=n*h,elapsed=d.time,solve=end-t0,fault=fault,finished=n==len(u),actuation=rates,
          config=sha(path/'config.json'),trace=sha(path/'trace.npz'),witness=sha(path/'witness.npz'),
          raw=digest(raw.data),control=digest(u[:n].data),states=digest(qs[:n].data),report=dict(
          final_lens_mm=(raw[-1,4:7]*1.e3).tolist(),final_ring_mm=(raw[-1,10:13]*1.e3).tolist(),
          glass_touch_radius_mm=(low[74:79]*1.e3).tolist(),peak_normal_N=hi[81],peak_glass_N=hi[83],
          peak_clamp_N=hi[50],peak_thread_N=hi[63],penetration_um=hi[80]*1.e6,max_niter=hi[2],
          lens_tilt_deg=np.degrees(np.arccos(np.clip(low[9],-1,1))),ring_tilt_deg=np.degrees(np.arccos(np.clip(low[15],-1,1))),
          ring_turn_deg=np.degrees(np.unwrap(raw[:,17])[-1]-raw[0,17]),
          end_preload_N=-tail[:,51].mean(),end_endstop_N=tail[:,68].mean(),end_vertical_N=tail[:,82].mean(),
          end_contact_sectors=int(max(tail[:,53])).bit_count(),end_roll_deg=np.degrees(np.arccos(np.clip(raw[-1,15],-1,1)))))
    (path/'summary.json').write_text(json.dumps(g,indent=2,allow_nan=False))
    print(key,'finished',n,n*h,rates['speed_ratio'],rates['effort_ratio'],g['report'],flush=True)
    return g
def run(key,config=None,route=None,meta=None):
    c=Cell(**(config or{}));p=Route(**(route or{}));a=Machine(c)
    return save_run(key,a,p,tape(a,p),meta)
if __name__=='__main__':run(sys.argv[1],*map(json.loads,sys.argv[2:]))
