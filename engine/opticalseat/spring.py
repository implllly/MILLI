"""Passive six-pad retaining ring and optical assembly. No commands beyond the AC-One joints."""
from runtime_paths import native_name
from .record import *
import opticalseat.record as old
@dataclass(frozen=True)
class Spring(Cell):
    housing:float=12.714
    start_angle:float=-178.
    pad_radius:float=.259
    pad_axis:float=12.08
    proud:float=.246
    travel:float=.137
    stiffness:float=955.
    viscous:float=.057
    pad_mass:float=.00000091
    pad_armature:float=.00000189
    phase:float=32.
    pad_mu:float=.103
    @property
    def seat_z(self):
        # First contact at the common normal of sphere and convex lens.
        h=self.curve+self.pad_radius
        return self.height-self.curve+(h*h-self.pad_axis**2)**.5-self.pad_radius+self.proud
    def check(self):
        super().check()
        assert .12<=self.proud<=self.pad_radius and self.step<=50.
        assert self.internal+.027<self.pad_axis-self.pad_radius and self.pad_axis+self.pad_radius<self.core-.027
        assert 0.<self.travel<self.proud and self.pad_mass>1.e-7 and self.stiffness>0.
        assert self.dt*math.sqrt(self.stiffness/(self.pad_mass+self.pad_armature))<1.2
class PadFixture(Fixture):
    def collar(self,pt,ori=None):
        super().collar(pt,ori)
        c=self.c;ring=self.w.find(".//body[@name='collar']")
        for i in range(6):
            angle=math.radians(c.phase+i*60.)
            a=circle(angle,c.pad_axis,c.pad_radius-c.proud)
            p=self.body(ring,'pin'+str(i),a)
            I=.4*c.pad_mass*(.001*c.pad_radius)**2
            create(p,'inertial',mass=c.pad_mass,pos=[0.,0.,0.],diaginertia=[I,I,I])
            create(p,'joint',name='foot'+str(i),type='slide',axis=[0.,0.,1.],limited='true',
                   range=mm([-.002,c.travel]),stiffness=c.stiffness,damping=c.viscous,armature=c.pad_armature,
                   solreflimit=[.000153,1.],solimplimit=[.976,.999,.000006,.5,2])
            u=self.geom(p,'tip'+str(i),'sphere',CORE,LENS|HUB|CADDY|NEST|BENCH|BOTH|DRIVE|GRIP,
                      c.pad_mu,size=.001*c.pad_radius)
            u.set('priority','3')
class Sprung(Machine):
    def __init__(self,c):
        self.c=c;a=PadFixture(c).compile()
        self.xml=a.xml
        Arms.__init__(self,a.m);m=self.m
        validate(m)
        assert m.nq==36 and m.nv==34 and m.nu==16 and m.neq==0 and m.ntendon==0
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.reset()
class PadMeter(Meter):
    width=112
    def __init__(self,a):
        self.a=a;self.m=m=a.m
        names=('barrel','lens','collar','edge0','edge1','chuck0','chuck1')
        self.ids=np.array([m.body(n).id for n in names]+[m.geom('seat0').id,m.geom('tip0').id],np.int32)
        assert all(m.geom('seat'+str(j)).id==j+self.ids[-2]for j in range(3))
        assert all(m.geom('tip'+str(j)).id==j+self.ids[-1]for j in range(6))
        assert list(m.jnt_qposadr)==[*range(16),16,23,*range(30,36)]and list(m.jnt_dofadr)==[*range(16),16,22,*range(28,34)]
        self.rates=np.zeros(81);fn=self.fn=ct.CDLL(str((OUT/native_name('spring')).resolve())).padstep
        ptr=ct.c_void_p;fn.restype=ct.c_int;fn.argtypes=[ptr,ptr,ptr,ct.c_int,ct.c_int,ptr,ptr]
        self.q=[];self.at=[]
def version():
    files=[str(OUT/native_name('spring'))]+['opticalseat/'+k for k in ('spring.py','flexmeter.c','build_flex.sh')]
    return {**old.sources(),**{k:sha(k)for k in files}}
def routine(**kw):
    ref=Route(mode='assemble',strokes=3,twist=99.,ramp=.731,takeup=.016,grip=.247,drop=.049,press=.075)
    return replace(ref,**kw)
if __name__=='__main__':
    c=Spring(**json.loads(sys.argv[1])if len(sys.argv)>1 else{})
    x=Sprung(c);w=PadMeter(x);z=np.empty((2500,112))
    w.advance(x.d,z)
    print(c.seat_z,c.ring_mass,c.travel,x.m.ngeom,x.m.nmeshface,z[-1,96:102]*1.e6,z[:,73].max(),x.hits()[:10],flush=True)
