"""Independent monitoring of through-bores, three rests and a passive gauge."""
from runtime_paths import native_name
from .cell import *
from spindlering.drive import save_observer
import ctypes as ct,hashlib
from time import perf_counter
def digest(a):return hashlib.sha256(a).hexdigest()
def sha(p):return digest(Path(p).read_bytes())
class Monitor:
    width=80
    def __init__(self,x):
        m=self.m=x.m;c=x.c
        self.ids=np.array([2,m.body("inspection").id,m.body("bridge_plate").id,*[m.site(q).id for q in ("shoe0","shoe1","point0","point1","apex")]],np.int32)
        self.tag=np.zeros(m.ngeom,np.int32)
        for i,name in enumerate(x.names):
            t=m.geom_contype[i]
            if t==FOOT:self.tag[i]=int(name[-1])
            if t==TRAY:self.tag[i]=2*int(name[-2])+int(name[-1])
            if t==PART and name=="bridge":self.tag[i]=1
            if t&GRIP and name.endswith("face"):self.tag[i]=1
        assert sorted(self.tag[m.geom_contype==TRAY])==list(range(4))
        assert self.tag[m.geom_contype==PART].sum()==1 and self.tag[(m.geom_contype&GRIP)>0].sum()==(8 if c.distributed else 2)
        self.fn=ct.CDLL(str((OUT/native_name('monitor')).resolve())).run_gauge
        self.fn.argtypes=[ct.c_void_p]*4+[ct.c_int,ct.c_int,ct.c_void_p,ct.c_void_p];self.fn.restype=ct.c_int
        self.rates=np.zeros(81)
    def advance(self,d,z):
        if not d.time:self.rates.fill(0.)
        assert z.shape==(len(z),self.width)and z.dtype==np.float64 and z.flags.c_contiguous and z.flags.writeable
        assert not d.qfrc_applied.any()and not d.xfrc_applied.any()
        p=self.fn(self.m._address,d._address,self.ids.ctypes.data,self.tag.ctypes.data,len(z),self.width,z.ctypes.data,self.rates.ctypes.data)
        if p or d.warning.number.sum():raise ArithmeticError((p,d.time,d.warning.number))
        assert not d.qfrc_applied.any()
    def summary(self):return ac.summary(self.rates,self.m)
def read_observer(path):
    with np.load(path,allow_pickle=False)as f:
        n,w,b,v=map(int,f['meta'])
        assert 0<n<2500001 and w==Monitor.width and b==16384 and v==1
        dest=np.empty((n,w),dtype='<u8')
        for j in range(0,n,b):
            a=f['chunk%d'%j];r=dest[j:j+b]
            assert a.shape==(8*w,len(r))and a.dtype==np.uint8
            np.bitwise_xor.accumulate(np.ascontiguousarray(a.T).view('<u8'),axis=0,out=r)
    return dest.view('<f8')
def stop(z):
    if not np.isfinite(z).all():return 'nonfinite'
    for i,b,k in ((52,.00025,'depth'),(55,42.,'pressure'),(48,12.,'crash'),(51,8.,'tool'),
        (21,2.,'loss'),(22,145.,'spin'),(35,3.,'stylus'),(1,.00345,'bottomed'),(79,80.,'load')):
        if z[:,i].max()>b:return k
    if z[:,1].min()<-.00053:return 'rebound'
    return ''
def name(x,z,j):
    a=z[z[:,j].argmax()]
    return [x.names[int(k)]for k in a[j+1:j+3]]
def stat(x,z):
    r=z[-1];p=z.max(0);c=x.c
    return ' '.join(('actual',*(f'{a:.5f}'for a in r[12:15]*1000.),
        'angles',*(f'{a:.4f}'for a in np.degrees([r[23],r[18],r[19]])),
        'err',*(f'{a:.4f}'for a in (r[12:15]-r[3:6])*1000.),
        'gap',f'{r[9]*1.e3:.4f}','jaw',*(f'{v:.4f}'for v in r[24:28]),
        'loads',*(f'{v:.4f}'for v in r[28:40]),'stroke',f'{r[1]*1.e3:.4f}','invalid',*(f'{v:.3g}'for v in [*p[46:52],p[63]]),
        'depth',f'{p[52]*1.e6:.2f}','F',f'{p[55]:.4f}',*name(x,z,55)))
def idle(c):
    x=Rig(c);w=Monitor(x);h=round(.001/c.dt);t=perf_counter()
    r=np.empty((222*h,w.width))
    w.advance(x.d,r);print(round(perf_counter()-t,3),stop(r),stat(x,r))
    print('end',stat(x,r[-h:]))
    print('rated',w.summary()['speed_ratio'],'weight',x.mass*9.81,'sum',r[-1,61],'plunger',r[-1,1]+c.probe_mass*9.81/c.probe_stiffness)
    assert abs(x.mass*9.81-r[-1,61])<.00002 and abs(r[-1,1]+c.probe_mass*9.81/c.probe_stiffness)<1.e-8
if __name__=='__main__':idle(Nest(**json.loads(sys.argv[1])if len(sys.argv)>1 else{}))
