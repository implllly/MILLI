"""Record time-coherent cable sections, loads and rates. The monitor never consults the reference trajectory."""
from runtime_paths import native_name
from .cell import *
from spindlering.drive import save_observer
class Monitor:
    width=128
    def __init__(self,x):
        m=self.m=x.m;c=x.c
        self.par=c.parameters
        self.sections=mm([*c.gates[:,0],-64.,0.])
        self.ids=np.array([c.n,m.body('cell').id,m.body('span0').id,m.body('plug').id,
                           *[m.site(k).id for k in ('pinch0','pinch1','cage0','cage1')]],np.int32)
        assert [m.body('span'+str(i)).id for i in range(c.n)]==list(self.ids[2]+np.arange(c.n))
        self.tag=np.full(m.ngeom,-1,np.int32)
        for i in range(m.ngeom):
            name=m.geom(i).name
            if name=='isolator':self.tag[i]=5
            if name.startswith('line')and m.geom_contype[i]==CORD:self.tag[i]=int(name[4:])
            if name.startswith('keeper')and m.geom_contype[i]==SADDLE:self.tag[i]=int(name[6])
            if name.startswith('ear')and m.geom_contype[i]&LIPS:self.tag[i]=int(name[3])
        assert list(self.tag[m.geom_contype==CORD])==list(range(c.n))
        assert np.all(self.tag[np.isin(m.geom_contype,[LIP0,LIP1,SADDLE])]>=0)
        self.fn=ct.CDLL(str((OUT/native_name('monitor')).resolve())).run_wire
        self.fn.argtypes=[ct.c_void_p]*6+[ct.c_int,ct.c_int,ct.c_void_p,ct.c_void_p];self.fn.restype=ct.c_int
        self.rates=np.zeros(81)
    def advance(self,d,z):
        if not d.time:self.rates.fill(0.)
        assert z.shape==(len(z),self.width)and z.dtype==np.float64 and z.flags.c_contiguous and z.flags.writeable
        assert not d.qfrc_applied.any()and not d.xfrc_applied.any()
        p=self.fn(self.m._address,d._address,self.ids.ctypes.data,self.tag.ctypes.data,self.par.ctypes.data,self.sections.ctypes.data,
                  len(z),self.width,z.ctypes.data,self.rates.ctypes.data)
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
    for i,b,k in ((104,.00055,'depth'),(107,32.,'pressure'),(100,12.,'crash'),(3,118.,'kink'),
                  (112,6.**2,'speed'),(5,830.,'spin'),(14,3.4,'loss'),(15,181.,'tumble')):
        if z[:,i].max()>b:return k
    return ''
def stat(x,z):
    r=z[-1];p=z.max(0)
    return ' '.join(('rmin','%.2f'%(1000./max(p[3],.0001)),'tip',*(f'{v:.3f}'for v in r[7:10]*1.e3),
        'grip',*(f'{v:.3f}'for v in r[89:93]),'feed','%.3f'%r[94],'tool',*(f'{v:.2f}'for v in r[83:85]*1.e3),
        'yz',' '.join('%.1f,%.1f'%(1000*r[37+12*j],1000*r[38+12*j])for j in range(3)),
        'clip',' '.join('%.1f'%a for a in np.degrees(p[24:30])),'deep','%.2f'%(p[104]*1.e6),
        'peak','%.3f'%p[107],*[x.names[int(k)]for k in z[z[:,107].argmax(),108:110]]))
def idle(c):
    x=Rig(c);d=x.d;w=Monitor(x);h=round(.001/c.dt);t0=perf_counter()
    p=np.empty((h*400,w.width))
    for j in range(400):
        z=p[j*h:j*h+h];w.advance(d,z)
        if j in (0,1,10,50,100,200,399) or stop(z):
            print('step',round(d.time,4),stat(x,z),stop(z),'t',round(perf_counter()-t0,2),flush=True)
            if stop(z):break
    print('warning',d.warning.number,'speed',w.summary()['speed_ratio'],'rv',p[:(j+1)*h,112].max(),flush=True)
if __name__=='__main__':idle(Plate(**json.loads(sys.argv[1])if len(sys.argv)>1 else{}))
