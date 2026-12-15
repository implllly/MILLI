"""Force and geometry trace acquired beside the physics solver, never exposed to image or proprioceptive agents."""
from runtime_paths import native_name
from .armfit import *
from edgekey.grade import Watch as Passive
import ctypes as ct
def key(k):
    prefix=0
    for tag,index in (('plus1_',1),('minus1_',2)):
        if k.startswith(tag):k=k[len(tag):];prefix=index*100
    if k.startswith('jaw')and k[3:].isdigit():
        i,j,l=[int(x)for x in k[3:]]
        return prefix+20+i*4+j*2+l
    return prefix+{'lug':1,'shoulder':2,'keycap':3,'bus':4,'press0':9}.get(k,0)
class Watch(Passive):
    width=84
    def __init__(self,x):
        self.m=m=x.m;self.c=x.c;self.names=x.names
        self.code=np.array([key(k)for k in x.names],dtype=np.int32)
        def addr(k):
            j=mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,k)
            return m.jnt_qposadr[j]if j>=0 else -1
        self.pos=np.array([addr('floating'),*[addr(p+k)for p in ('','plus1_','minus1_')for k in ('open','push')],
              *[m.site(k).id for k in ('clip0','clip1','vertex','end')],addr('tail0')],np.int32)
        assert self.pos.shape==(12,)and self.pos[-1]+44==m.nq
        self.lib=OUT/native_name('sense')
        self.fn=ct.CDLL(str(self.lib.resolve())).collect
        self.fn.argtypes=[ct.c_void_p]*4+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
def position(c,q):
    return (q*1000.-c.at)@c.R
def local(c,r):
    t=position(c,r[...,1:4])
    Q=Rot.from_quat(np.roll(r[...,4:8],-1,axis=-1)).as_matrix()
    return t,c.R.T@Q
def tag(w,z,j=40):
    r=z[z[:,j].argmax()]
    return '/'.join(w.names[int(k)]for k in r[j+1:j+3])+f'={r[j]:.4f}'if r[j]>.00001 else '-'
def describe(w,d,t,stage):
    c=w.c;r=t[-1]
    p,A=local(c,r)
    shift=p-c.source if stage in ('rest','align','descend','bite','grip','gentle','take') else p
    ctr=position(c,r[50:53]);tool=position(c,r[53:56]);pad=ctr-[0,0,c.hold]-p
    return '%7s %s  tip %s  grip offset %s  angle %s  pad %s button %.3f %.3f clamp %s peak %s  bad %s'%(
        stage,round(d.time,3),np.round(shift,4),np.round(pad,4),np.round(Rot.from_matrix(A).as_euler('xyz',degrees=True),3),
        np.round(r[14:18],2),r[9]*1.e3,r[19],np.round(r[22:24],3),np.round(t[:,[18,19,22,23,30,31,34,43]].max(0),3),tag(w,t))
def cutoff(z):
    for n,k,f in [('collision',40,8.5),('press',19,12.),('support',34,12.),('guide',30,12.5),('collar',31,12.5),
                  ('overlap',43,112.),('clamp',23,18.),('pocket',22,19.)]:
        if z[:,k].max()>f:return n+'_limit'
    return ''
def start(c):
    return np.r_[c.source+[0.,0.,22.],17.,c.press+[-42.,0.,26.],22.]
class Unit(Pair):
    def __init__(self,c):
        super().__init__(c,True);self.reset()
        assert not self.m.body_gravcomp[self.m.body('ferrule').id]
        assert not self.m.body_gravcomp[self.m.body('line10').id]
    def reset(self):
        mj.mj_resetData(self.m,self.d)
        v=start(self.c)
        self.pose(v[:4],v[4:])
        if self.d.ncon:raise ValueError(('initial collision',self.hits()))
if __name__=='__main__':
    x=Unit(Cell());w=Watch(x);a=np.empty((4200,w.width))
    w.advance(x.d,a);print(describe(w,x.d,a,'rest'));print(a[-1].round(4),w.pos)
