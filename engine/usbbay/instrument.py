"""Sweep an isolated test machine along a real trajectory. One SI physics step per recorded input.
The encoders, axial reaction, actuator force and corresponding contacts have separate records.
"""
from runtime_paths import native_name
from .coupon import *
from pathlib import Path
import ctypes as ct
import hashlib
COLUMNS='time_s command_mm actual_mm velocity_mm_s axial_drive_N axial_reaction_N shield_N latch_N end_N shell_N wrong_peak_N penetration_um shapeA shapeB active_min pin_min_N drive_min_N drive_max_N solver_max ncon_max'.split()+[f'pin{i:02d}_N'for i in range(16)]+'depth_max_mm reaction_max_N reaction_min_N stop_max_N'.split()
assert len(COLUMNS)==40
def nameid(x):
    if x.startswith('contact'):return 1+int(x[7:])
    if x.startswith('land'):return 21+int(x[4:])
    if x.startswith('ground'):return 41+int(x[6:])
    if x.startswith('latch'):return 51+int(x[5:])
    if x.startswith('datum_stop'):return 60
    if x.startswith(('liner','insulator','rear_')):return 61
    if x.startswith('shell'):return 62
    if x.startswith('tongue'):return 63
    return 0
class Device:
    def __init__(self,c,vel=12.5,hop=.00025,**kw):
        self.c=c;self.vel=vel
        a,m,d,j=build(c,**kw)
        self.m=m;self.d=d
        assert d.ncon==0 and m.neq==0
        self.j=m.joint('slide').id
        self.bits=16 if c.part=='c'else 4
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.tag=np.array(list(map(nameid,self.names)),dtype=np.int32)
        if c.part=='c'and kw.get('flip',False):
            mask=(self.tag>0)&(self.tag<17);self.tag[mask]=17-self.tag[mask]
        self.ids=[]
        self.hop=max(1,int(round(hop/m.opt.timestep)))
        self.fn=ct.CDLL(str((ROOT/native_name('meter')).resolve())).stroke
        P,I,D=ct.c_void_p,ct.c_int,ct.c_double
        self.fn.argtypes=[P,P,P,I,I,D,D,I,I,I,P];self.fn.restype=I
        self.vel=vel
        self.stage=-.85
    def go(self,target,seconds=None):
        u=self.hop*self.m.opt.timestep
        if seconds is None:seconds=abs(target-self.stage)/self.vel
        rows=max(1,math.ceil(seconds/u))
        z=np.zeros((rows,40),dtype=np.float64)
        rc=self.fn(self.m._address,self.d._address,self.tag.ctypes.data,self.j,0,self.stage,target,rows*self.hop,self.hop,self.bits,z.ctypes.data)
        assert not rc and not self.d.warning.number.any()and np.isfinite(z).all(),(rc,self.d.warning.number)
        self.stage=target
        return z
    def cycle(self):
        R=self.c.spec.nominal
        forward=self.go(R+.05)
        hold=self.go(R+.05,.025)
        backward=self.go(-.85)
        rest=self.go(-.85,.008)
        z=np.vstack([forward,hold,backward,rest])
        i=int(np.argmax(z[:,11]))
        stop=(forward[:,39]<.01)&(forward[:,2]<R-.014)
        valid=backward[:,39]<.01
        end=hold[len(hold)//2:]
        x=forward[stop];u=backward[valid]
        w=dict(insertion=float(x[:,17].max()),extraction=float(-u[:,16].min()),depth=float(end[-1,2]),
               pin_count=int(end[:,14].min()),minimum_N=float(end[:,15].min()),ear_min_N=float(end[:,7].min()),endstop_N=float(end[:,8].mean()),
               max_pen_um=float(z[i,11]),deepest=[self.names[int(j)]for j in z[i,12:14]],
               num_iter=int(z[:,18].max()),wrong_N=float(z[:,10].max()),max_N=float(z[:,17].max()),stop_peak_N=float(z[:,39].max()),
               return_mm=float(rest[-1,2]),tightest_travel_mm=float(forward[forward[:,14]==self.bits,2].min())if any(forward[:,14]==self.bits)else None)
        for col,q in [('insertion',x),('extraction',u)]:
            step=round(.005/(self.hop*self.m.opt.timestep))
            r=np.convolve(q[:,4],np.ones(step)/step,mode='valid')
            w[col+'_smooth5ms']=float(r.max()if col=='insertion'else-r.min())
        return w,z,[len(y)for y in [forward,hold,backward,rest]]
def trial(dst,conf,kw,count=1):
 out=ROOT/dst;out.mkdir(exist_ok=False,parents=True)
 t=time.time();c=Build(**conf);m=Device(c,**kw)
 files=['components.py','datums.py','instrument.py','meter.c','coupon.py','type'+c.part+'.py']
 hashes={s:hashlib.sha256((Path('usbbay')/s).read_bytes()).hexdigest()for s in files}
 plan=dict(input=asdict(c),machine=kw,columns=COLUMNS,ngeom=m.m.ngeom,ntri=m.m.nmeshface,ndof=m.m.nv,nbody=m.m.nbody,
           target_speed_mm_s=m.vel,hop=m.hop,cycles=count,source=hashes,labels=m.names,version=mj.__version__)
 (out/'config.json').write_text(json.dumps(plan,indent=2))
 print(dst,m.vel,'mm/s',m.m.ngeom,'geoms',m.m.nmeshface,'tri',flush=True)
 for i in range(1,count+1):
    w,data,lengths=m.cycle()
    w.update(elapsed=time.time()-t,cycle=i,samples=lengths)
    np.savez_compressed(out/('cycle%02d.npz'%i),data=data)
    (out/('cycle%02d.json'%i)).write_text(json.dumps(w,indent=2,allow_nan=False))
    print(dst,i,{k:round(v,5)if type(v)==float else v for k,v in w.items()},flush=True)
if __name__=='__main__':trial(sys.argv[1],json.loads(sys.argv[2]),json.loads(sys.argv[3]),int(sys.argv[4]))
