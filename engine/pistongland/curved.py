"""Refine the rest surface independently of the material integration mesh."""
from runtime_paths import native_name
from .station import *
from .clearance import throat
import copy
@dataclass(frozen=True)
class Curved(Cell):
    subarc:int=3
    def guard(self):
        super().guard()
        assert 1<=self.subarc<=9 and self.reach<1.31
    @property
    def half_arc(self):return math.pi*self.reach/(self.subarc*self.n)
    @property
    def bound(self):
        if self.subarc==1:return math.hypot(self.R,self.chord*self.reach*.5)-self.R
        return self.R*math.tan(.5*self.half_arc)**2
    def local_path(self):
        if self.subarc==1:
            h=self.chord*self.reach*.5;return np.array([[0.,-h,0.],[0.,h,0.]])
        # A straight chord has radius rho at the endpoints and rho*cos(a) in the middle.
        # Setting their mean to R minimises maximum radial error, with equal opposite deviations.
        a=self.half_arc
        theta=np.linspace(-self.subarc*a,self.subarc*a,self.subarc+1)
        rho=2.*self.R/(1.+math.cos(a))
        return np.c_[rho*np.cos(theta)-self.R,rho*np.sin(theta),np.zeros(len(theta))]
def label(i,j):return 'cord'+str(i)+('s'+str(j)if j else'')
class ArcShop(Shop):
    def ring(self,pos):
        super().ring(pos)
        c=self.c
        if c.subarc==1:return
        path=c.local_path()
        for i in range(c.n):
            body=self.w.find(".//body[@name='rub%d']"%i)
            g=body.find('geom')
            assert g.get('name')==label(i,0)and len(body.findall('geom'))==1
            body.remove(g)
            for j,(a,b) in enumerate(zip(path,path[1:])):
                q=copy.deepcopy(g);q.set('name',label(i,j));q.set('fromto',attr(mm([*a,*b])))
                body.append(q)
class ArcMeter(Meter):
    def __init__(self,x):
        c=self.c=x.c;m=self.m=x.m
        self.par=c.params;self.P=mm(c.at);self.q=m.joint('rub0').qposadr[0];self.v=m.joint('rub0').dofadr[0]
        self.g=m.geom('cord0').id
        self.index=np.array([c.n,m.body('rub0').id,self.g,self.q,self.v,m.joint('spring0').qposadr[0],c.subarc],np.int32)
        self.tag=np.zeros(m.ngeom,np.int32)
        for i in range(m.ngeom):
            k=m.geom(i).name
            if k.startswith('nose'):self.tag[i]=int(k[4:])+1
        self.dll=OUT/native_name('curved');self.fn=ct.CDLL(str(self.dll.resolve())).simulate
        self.fn.argtypes=[ct.c_void_p]*6+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
        assert m.nv==self.v+6*c.n and m.nq==self.q+7*c.n
        assert [m.geom(label(i,j)).id for i in range(c.n)for j in range(c.subarc)]==list(range(self.g,self.g+c.n*c.subarc))
        assert np.all(m.body_gravcomp[self.index[1]:self.index[1]+c.n]==0.)
        self.ceiling=m.geom_aabb[self.g:self.g+c.n*c.subarc].copy()
    def prepare(self,d):
        # Same isochoric contraction as the reference model and passive kernel.
        xyz=d.qpos[self.q:].reshape(-1,7)[:,:3];c=self.c
        edge=np.linalg.norm(np.roll(xyz,-1,axis=0)-xyz,axis=1)/(.001*c.chord)
        r=c.r0*.001*(1.+c.contraction*(1./np.sqrt(.5*(edge+np.roll(edge,1)))-1.))
        assert np.all(r>0.)and np.max(r)<=c.r0*.001*1.25
        self.m.geom_size[self.g:self.g+c.n*c.subarc,0]=np.repeat(r,c.subarc)
        mj.mj_forward(self.m,d)
class ArcMachine(Production):
    def __init__(self,c):
        self.c=c;self.frame=ToolFrame(c);die=ArcShop(c)
        self.xml=ET.tostring(die.root,encoding='unicode')
        m=mj.MjModel.from_xml_string(self.xml)
        Arms.__init__(self,m);validate(m)
        self.meter=ArcMeter(self)
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        assert m.nu==16 and m.neq==0 and m.ntendon==0
        assert self.meter.q==24 and self.meter.v==24 and self.meter.index[5]==16
        self.reset()
    def bound(self):
        # Compiled arcs, measured in their own material frames, before isotropic change of radius.
        m=self.m;c=self.c;start=self.meter.g
        maxdev=0.
        for i in range(c.subarc):
            o=m.geom(start+i)
            t=Rot.from_quat(np.roll(o.quat,-1)).as_matrix()[:,2]
            u=o.pos*1000.+[c.R,0.,0.];half=o.size[1]*1.e3
            closest=np.clip(-np.dot(t,u),-half,half)
            v=np.array([u+k*t for k in (-half,closest,half)])
            maxdev=max(maxdev,np.max(abs(np.linalg.norm(v[:,:2],axis=1)-c.R)))
        assert abs(maxdev-c.bound)<1.e-7
        return maxdev
def curve_sources():
    return {**rate_sources(),**{k:sha(k)for k in ['pistongland/curved.py','pistongland/compile_curved.py',
        'pistongland/clearance.py','pistongland/station.py','pistongland/grade.py','railmount/grade.py',str(OUT/native_name('curved'))]}}
def verify():
    c=Cell();base=Production(c);m=base.m;v=[]
    for count in (1,2,3,5):
        u=ArcMachine(Curved(**asdict(c),subarc=count));d=u.d
        assert m.nq==u.m.nq and m.nv==u.m.nv
        for name in ('body_mass','body_ipos','body_inertia','body_quat','jnt_pos','qpos0','actuator_gainprm','cam_pos'):
            np.testing.assert_array_equal(getattr(m,name),getattr(u.m,name))
        assert u.m.ngeom==m.ngeom+c.n*(count-1)
        data=np.empty((2000,u.meter.width));u.meter.advance(d,data)
        if count==1:
            assert u.xml==base.xml
            compare=np.empty_like(data);base.meter.advance(base.d,compare)
            np.testing.assert_array_equal(compare,data);np.testing.assert_array_equal(d.qpos,base.d.qpos)
        print(count,u.m.ngeom,u.m.nmeshface,1.e3*u.bound(),data[-1,43],data[-1,84],data[:,31].max(),flush=True)
        v.append((count,u.m.ngeom,u.bound()))
    return v
if __name__=='__main__':verify()
