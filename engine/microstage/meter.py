"""Per-integration-step glass pose, fixture clearances, AC joint limits, surface touches and contact loads."""
from runtime_paths import native_name
from .cell import *
from spindlering.drive import save_observer
import ctypes as ct,hashlib
from time import perf_counter
def digest(a):return hashlib.sha256(a).hexdigest()
def sha(p):return digest(Path(p).read_bytes())
class Monitor:
    width=160
    def __init__(self,x):
        m=self.m=x.m;c=x.c
        self.n=n=3+int(c.twin>=0)
        self.ids=np.array([n,m.body('deck').id,m.body('glass0').id,*[m.site(q).id for q in ('edge0','edge1','probe0','probe1')],
             m.geom('probe'+str(int(c.rsign==1))+'tip').id],np.int32)
        assert [m.body('glass'+str(i)).id for i in range(n)]==list(self.ids[2]+np.arange(n))
        self.tag=np.zeros(m.ngeom,np.int32)
        for i in range(m.ngeom):
            name=m.geom(i).name;t=m.geom_contype[i]
            if t in (GLASS,PAD,RAIL):self.tag[i]=int(name[-1])
            if t==RACK and name.startswith('clip'):self.tag[i]=1
            if t&PINCH:
                if name.endswith('rubber'):self.tag[i]=1
                elif 'ledge'in name:self.tag[i]=2
        assert list(self.tag[m.geom_contype==GLASS])==list(range(n)) and self.tag[m.geom_contype==RAIL].sum()==1
        assert np.sum(self.tag[(m.geom_contype&PINCH)>0]==1)==2 and self.tag[m.geom_contype==RACK].sum()==6
        self.fn=ct.CDLL(str((OUT/native_name('monitor')).resolve())).run_stage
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
def pane(r,j):return r[...,(j+1)*32:(j+2)*32]
def stop(z):
    if not np.isfinite(z).all():return 'nonfinite'
    for i,b,k in ((16,.00036,'depth'),(19,27.,'pressure'),(12,12.,'jaw'),(13,12.,'probe'),(14,5.,'crash')):
        if z[:,i].max()>b:return k
    if np.max(np.abs(z[:,2]))>120.:return 'hinge'
    if np.max(z[:,41::32])>3. or np.max(z[:,42::32])>158.:return 'loss'
    return ''
def name(x,z,j):
    a=z[z[:,j].argmax()]
    return [x.names[int(k)]for k in a[j+1:j+3]]
def stat(x,z):
    r=z[-1];p=z.max(0);s=pane(r,x.c.target_slot);q=pane(p,x.c.target_slot)
    return ' '.join(('theta',f'{np.degrees(r[1]):.3f}','press',f'{r[11]:.4f}',
        'actual',*(f'{a:.4f}'for a in s[:3]*1000.),
        'angles',*(f'{a:.4f}'for a in np.degrees([s[4],s[6],s[7]])),
        'err',*(f'{a:.3f}'for a in (s[:3]-r[3:6])*1000.),
        'gap',f'{r[9]*1.e3:.4f}','jaw',*(f'{v:.4f}'for v in s[11:13]),
        'table',*(f'{v:.4f}'for v in s[13:19]),'invalid',*(f'{v:.3g}'for v in [p[12],p[13],p[14],p[15],q[19],q[20],q[21],q[22],q[23],q[25]]),
        'deep',f'{p[16]*1.e6:.2f}','F',f'{p[19]:.4f}',*name(x,z,19)))
def idle(c):
    x=Rig(c);w=Monitor(x);h=round(.001/c.dt);t=perf_counter()
    r=np.empty((300*h,w.width))
    w.advance(x.d,r);print(round(perf_counter()-t,3),stop(r),stat(x,r))
    print('end',stat(x,r[-h:]))
    print('glass',[(pane(r[-1],j)[:3]*1.e3).tolist()for j in range(w.n)])
    print('rated',w.summary()['speed_ratio'])
if __name__=='__main__':idle(Deck(**json.loads(sys.argv[1])if len(sys.argv)>1 else{}))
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
