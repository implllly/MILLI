"""Passive sampling at MuJoCo's physics rate. Hidden from public observations and motor control."""
from runtime_paths import native_name
from .path import *
import ctypes as ct
from time import perf_counter
STORE=OUT/'runs'
def textsha(t):return hashlib.sha256(t.encode()).hexdigest()
def key(n,c):
    if n.startswith('pad')and len(n)==6 and n[3:].isdigit():
        i,j,k=map(int,n[3:]);return 1+4*i+2*j+k
    if n.startswith('button'):return 10+int(n[-1])
    if n.startswith('pylon'):return 13
    if n.startswith('rest'):return 14
    if n=='pegp'or n.startswith(f'cheekp{c.n}_'):return 15
    if n=='pegm'or n.startswith(f'cheekm{c.n}_'):return 16
    if n.startswith('flat'):return 17
    return 0
def rim(c,m):
    curves=[]
    for sign in (1,-1):
        for j in range(c.n+1):
            b=m.body(link_name(sign,j)).id
            a,t=c.segment(j);k=c.facets
            if j==0:
                if sign<0:continue
                a=-t
            if j==c.n:k=max(2,round(k*(c.edge-a)/c.pitch))
            R=c.radius/math.cos(.5*(t-a)/k)
            pts=unit(np.linspace(a,t,k+1))*[R,R*sign]
            # Check endpoints against the mesh after the split at each tooling hole.
            shape=np.vstack(parts(c,j,sign))
            assert np.linalg.norm(pts[:,None,:]-shape[None,:,:],axis=-1).min(1).max()<1.e-7
            curves.extend((b,*p,*q)for p,q in zip(pts[:-1],np.diff(pts,axis=0)))
    return np.array(curves)
class Watch:
    width=96
    def __init__(self,x):
        self.c=c=x.c;self.m=m=x.m;self.names=x.names
        self.code=np.array([key(k,c)for k in self.names],np.int32)
        r=rim(c,m);self.px=np.r_[.5*c.t,r.ravel()]
        assert self.px.flags['C_CONTIGUOUS']and self.px.dtype==np.float64
        def addr(name):return m.joint(name).qposadr[0]
        self.pos=np.array([addr('outer_race'),addr('ring'),c.n*2,
                   *[m.site(k).id for k in ('left0','left1','rack_axis','tipp','tipm','eyep','eyem')],
                    m.joint('arcp1').id,0,0,m.body('spindle').id,len(r)],np.int32)
        assert self.pos.shape==(15,) and addr('inner_race')==m.nq-1 and addr('ring')==18
        order=[m.joint('arc'+s+str(j)).id for s in 'pm'for j in range(1,c.n+1)]
        assert order==list(range(self.pos[10],self.pos[10]+2*c.n))
        self.lib=OUT/native_name('sense');self.fn=ct.CDLL(str(self.lib.resolve())).collect
        self.fn.argtypes=[ct.c_void_p]*5+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
    def advance(self,d,r):
        assert r.dtype==np.float64 and r.flags['C_CONTIGUOUS']and r.flags['WRITEABLE']and r.shape==(len(r),self.width)and len(r)>0
        h=self.fn(self.m._address,d._address,self.code.ctypes.data,self.pos.ctypes.data,self.px.ctypes.data,len(r),self.width,r.ctypes.data)
        if h or d.warning.number.any():raise ArithmeticError((h,d.warning.number.tolist()))
def position(c,x):return (x*1000.-c.at)@c.R
def tilt(q):return np.degrees(np.arccos(np.clip(1.-2.*(q[...,1]**2+q[...,2]**2),-1.,1.)))
def label(w,r,index=50):
    a=r[r[:,index].argmax()]
    return '/'.join(w.names[int(v)]for v in a[index+1:index+3]) if a[index]>.00001 else '-'
def fmt(q):return ' '.join(f'{z:.5g}' for z in np.ravel(q))
def desc(w,r):
    z=r[-1];c=w.c
    return 'b '+fmt(position(c,z[1:4]))+' r '+fmt(position(c,z[8:11]))+' edge '+fmt(z[80:84])+' lift '+fmt(z[[25,31,33,35]])+' peaks '+fmt(r[:,[32,34,39,42,44,46,48,53,56,57,84]].max(0))+' '+label(w,r)+' '+label(w,r,53)
def cutoff(r):
    for k,j,b in [('incident',84,4.),('bore',32,24.),('race',34,39.),('lip',46,110.),('land',48,39.),
                ('channel',44,435.),('pto',39,179.),('mto',40,179.),('base',42,43.),('pad',36,26.),('overlap',53,54.)]:
        if r[:,j].max()>b:return k+'_limit'
    return ''
def diagnostic(c,archive):
    x=Module(c);m=x.m;d=x.d;w=Watch(x)
    mask=mj.mjtState.mjSTATE_INTEGRATION
    n=round(.001/m.opt.timestep)
    with np.load(OUT/'debug'/archive/'record.npz')as f:
        u=f['commands'];q=f['qpos'];k=f['stages']
    print(m.ngeom,m.nq,m.nv,m.nbody,w.pos,len(w.px),flush=True)
    r=np.empty((n,w.width))
    for phase in ('rest','grasp','carry','seat','park','flexed','raise','wait','contract','eject','installed','pull','withdraw'):
        with np.load(OUT/'debug'/archive/(phase+'.npz'))as f:
            j=int(f['end'])+1
            assert hashlib.sha256(x.xml.encode()+u[:j].tobytes()).hexdigest()==f['digest']
            mj.mj_setState(m,d,f['state'],mask)
        d.ctrl[:]=u[j];w.advance(d,r);np.testing.assert_array_equal(d.qpos,q[j])
        print(phase,desc(w,r),flush=True)
if __name__=='__main__':diagnostic(Cell(step=20.),'M01')
