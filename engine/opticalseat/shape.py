"""LA1509-sized lens and an interrupted SM1-thread cell for edge loading. mm, g, degrees."""
from .reach import *
from xml.etree import ElementTree as ET
from pistongland.model import attr,create,mm
from pathlib import Path
from time import perf_counter
import json,hashlib,sys
import mujoco as mj
OUT=Path('experiments/opticalseat')
LENS,TUBE,SEAT,INNER,CORE,TOOTH,BENCH,NEST,CADDY,LEFT,RIGHT,SHOE0,SHOE1,DRIVE0,DRIVE1,SHELL= [1<<j for j in range(16)]
RIM=CORE|TOOTH
HUB=TUBE|SEAT|INNER
BOTH=LEFT|RIGHT
GRIP=SHOE0|SHOE1
DRIVE=DRIVE0|DRIVE1
MOVING=LENS|RIM|BOTH|GRIP|DRIVE
def quaternion(a):return np.roll(Rot.from_matrix(a).as_quat(),1)
def circle(alpha,r,z=0.):
    return [r*math.cos(alpha),r*math.sin(alpha),z]
@dataclass(frozen=True)
class Optic(Datum):
    X:float=399.
    Y:float=4.
    ltheta:float=19.
    rtheta:float=-30.
    right:tuple=(-5.,0.,27.)
    # Lens diameter selected near the lower tolerance. Physical flat face is at z=0.
    radius:float=12.672
    curve:float=51.5
    edge:float=2.
    glass_density:float=2.51
    clear:float=11.43
    bevel:float=.099
    glass_mu:float=.19
    # 1.035"-40, nominal. Crest, root, thread runout, flute and face geometry are fixture choices.
    pitch:float=.635
    outer:float=13.122
    core:float=12.778
    hole:float=12.842
    root:float=13.186
    start:float=.244
    end:float=2.995
    high:float=3.31
    depth:float=1.57
    male:float=.037
    female:float=.047
    thread_mu:float=.107
    internal:float=11.50
    width:float=2.
    fillet:float=.126
    flank:float=30.
    wall:float=16.
    housing:float=12.827
    window:float=17.5
    step:float=25.
    tau:float=128.
    lobe_tau:float=207.
    slices:int=144
    bodysegs:int=112
    # Cup, mount and coating details.
    inverse:bool=False
    no_ridge:bool=False
    no_thread:bool=False
    pad:float=.198
    condim:int=3
    @property
    def dt(self):return self.step*1.e-6
    @property
    def height(self):return self.edge+self.curve-math.sqrt(self.curve**2-self.radius**2)
    def z(self,r):return self.height-self.curve+np.sqrt(self.curve**2-r*r)
    @property
    def seat_z(self):return self.z(self.internal+self.fillet)
    @property
    def slope(self):return math.tan(math.radians(self.flank))
    @property
    def travel(self):return self.contact_z-self.seat_z
    @property
    def angular_width(self):return self.male+self.female+(self.outer-self.hole)*self.slope
    @property
    def contact_z(self):return self.end-self.start+self.angular_width
    @property
    def pilot(self):return self.housing-self.radius
    @property
    def seal(self):return .5*self.pitch-self.angular_width
    def lens_inertia(self):
        # Integrate annular slices of the polished shape. Small edge breaks excluded.
        n=16384;r=(np.arange(n)+.5)*(self.radius/n)
        h=self.z(r)
        dm=r*math.tau*h*self.radius/n*self.glass_density*1.e-6
        d=dm.sum();b=np.dot(dm,h*.5)/d
        I=(dm*r*r).sum()*1.e-6
        J=(dm*(.5*r*r+h*h/12.+(.5*h-b)**2)).sum()*1.e-6
        return d,b,[J,J,I]
    @property
    def ring_mass(self):
        # Anodised Al, triangular ridges occupied for ~50% of the pitch.
        rm=self.core+(self.outer-self.core)*.414
        return math.pi*(rm*rm-self.internal**2)*self.width*2.70*1.e-6
    def check(self):
        assert self.radius<self.housing<=self.hole and self.clear<self.internal and self.pilot>0.
        assert self.core<self.hole<self.outer<self.root and self.start>self.male+(self.outer-self.core)*self.slope
        assert .005<self.seal and 48<=self.bodysegs<=360 and 60<=self.slices<=360 and self.width>2.*self.start
        assert 0.<self.step<=.5*min(self.tau,self.lobe_tau) and abs(.001/self.dt-round(.001/self.dt))<1.e-6
    def glass_profile(self):
        r=self.radius;b=self.bevel;edge=self.edge
        rings=np.array([r-b,r, r, r-b,12.38,12.,11.84,11.67,11.57,11.47,11.37,11.1,*np.arange(10.5,.1,-.65)])
        return list(zip(rings,[0.,b,edge-b,*self.z(rings[3:])]))
    def collar_profile(self):
        r=self.internal;t=self.fillet;h=self.width;q=self.core
        return [(r,t),(r+t,0.),(q-.11,0.),(q,.11),(q,h-.083),(q-.083,h),(r+.10,h),(r,h-.10)]
    def permitted(self,theta):
        return abs(math.cos(theta))>=math.sin(math.radians(self.window))
    def ridge(self,outer=True):
        # One complete sweep of material per pitch. Chords follow the actual right-handed lead.
        n=self.slices;d=math.tau/n
        if outer:
            r,g,b=self.outer,self.core-.006,self.male
            first,last=0,math.floor(n*(self.width-2*self.start)/self.pitch)
            z=self.start
        else:
            r,g,b=self.hole,self.root+.006,self.female
            first,last=-math.floor(n*(self.end-self.depth)/self.pitch),0
            z=self.end
        h=b+abs(r-g)*self.slope
        for i in range(first,last):
            if not outer and not self.permitted(d*(i+.5)):continue
            pts=[]
            for j in (i,i+1):
                Z=z+self.pitch*j/n
                for a,q in ((r,-b),(r,b),(g,h),(g,-h)):pts.append(circle(j*d,a,Z+q))
            yield pts
class Die:
    def __init__(self,c,root=None):
        c.check();self.c=c
        if root is None:
            root=ET.Element('mujoco',model='Precision optical cell')
            create(root,'compiler',angle='radian',inertiafromgeom='auto')
            create(root,'option')
            create(root,'worldbody')
        self.root=root;self.w=root.find('worldbody')
        if root.find('asset')is None:create(root,'asset')
        self.assets=root.find('asset')
        opt=root.find('option')
        opt.attrib.update(timestep=attr(c.dt),integrator='implicitfast',solver='Newton',iterations='36',tolerance='1e-11',
                          gravity='0 0 -9.81',cone='elliptic',jacobian='sparse',impratio='4')
        # Convex decompositions already give multiple independent contact patches.
        flags=opt.find('flag')
        if flags is None:flags=create(opt,'flag')
        flags.set('multiccd','disable')
    def body(self,p,name,x,R=None,**k):
        if R is not None:k['quat']=quaternion(R)
        return create(p,'body',name=name,pos=mm(x),**k)
    def geom(self,p,name,ty,cat,mask,mu=.2,**kw):
        c=self.c
        elastic=bool(cat&(GRIP|DRIVE))
        tau=c.lobe_tau if elastic else c.tau
        return create(p,'geom',name=name,type=ty,contype=cat,conaffinity=mask,condim=(c.condim if elastic else 3),
               priority=4 if elastic else 2 if cat==LENS else 1,
               friction=[mu,.00021,.000009],solref=[tau*1.e-6,1.],
               solimp=[.822,.983,.000079,.5,2]if elastic else [.942,.998,.000021,.47,2],**kw)
    def mesh(self,p,k,points,cat,mask,mu=.2):
        create(self.assets,'mesh',name=k,vertex=mm(points).ravel(),inertia='convex')
        return self.geom(p,k,'mesh',cat,mask,mu,mesh=k)
    def band(self,p,key,profile,cat,mask,mu=.2,select=None,n=0):
        c=self.c;n=n or c.bodysegs
        for i in range(n):
            mid=math.tau*(i+.5)/n
            if select and not select(mid):continue
            v=[circle(j*math.tau/n,r,z)for j in (i,i+1)for r,z in profile]
            self.mesh(p,key+str(i),v,cat,mask,mu)
    def glass(self,pt,ori=None):
        c=self.c;mu=c.glass_mu
        if ori is None:ori=np.eye(3)
        p=self.body(self.w,'lens',pt,ori)
        create(p,'freejoint',name='optic')
        m,b,I=c.lens_inertia()
        create(p,'inertial',pos=mm([0.,0.,b]),mass=m,diaginertia=I)
        vertices=[circle(i*math.tau/c.slices,r,z)for r,z in c.glass_profile()for i in range(c.slices)]
        vertices.append([0.,0.,c.height])
        self.mesh(p,'glass',vertices,LENS,HUB|RIM|BENCH|NEST|CADDY|BOTH|GRIP|DRIVE,mu)
    def collar(self,pt,ori=None):
        c=self.c
        p=self.body(self.w,'collar',pt,ori)
        create(p,'freejoint',name='ring')
        m=c.ring_mass
        I=.5*m*((.001*c.internal)**2+(.001*(c.core+.414*(c.outer-c.core)))**2)
        J=.5*I+m*(.001*c.width)**2/12.
        create(p,'inertial',mass=m,pos=mm([0.,0.,.5*c.width]),diaginertia=[J,J,I])
        mask=HUB|LENS|NEST|CADDY|GRIP|DRIVE|BOTH|BENCH
        self.band(p,'land',c.collar_profile(),CORE,mask,.154)
        if not c.no_ridge:
            for i,pts in enumerate(c.ridge()):self.mesh(p,'male'+str(i),pts,TOOTH,mask,c.thread_mu)
    def cell(self,p):
        c=self.c;a=c.housing;b=c.root;r=c.wall;t=c.high
        mask=MOVING
        def band(k,pr,cat=TUBE,select=c.permitted):
            self.band(p,k,pr,cat,mask,c.thread_mu if cat==INNER else .169,select)
        band('recess',[(a,-.14),(r,-.14),(r,1.277),(a+.19,1.277),(a,1.07)])
        band('sleeve',[(b,1.276),(r,1.276),(r,t-.165),(r-.151,t),(b+.132,t),(b,t-.162)])
        band('under',[(11.54,-3.8),(r,-3.8),(r,-.151),(11.54,-.151)],select=None)
        # Three 0.62 mm diameter pads in the non-clear edge margin. Rim relieved below them.
        for i in range(3):
            self.geom(p,'seat'+str(i),'sphere',SEAT,mask,.17,pos=mm(circle(math.radians(8.+120.*i),12.09,-.31)),size=.00031)
        if not c.no_thread:
            for i,pts in enumerate(c.ridge(False)):self.mesh(p,'female'+str(i),pts,INNER,mask,c.thread_mu)
    def compile(self):
        self.xml=ET.tostring(self.root,encoding='unicode')
        self.m=m=mj.MjModel.from_xml_string(self.xml)
        assert not m.neq and not m.ntendon
        self.d=mj.MjData(m);mj.mj_forward(m,self.d)
        return self
def coupon(c,psi=-300.,raise_by=.014,with_glass=True):
    a=Die(c)
    a.cell(a.body(a.w,'mount',[0.,0.,0.]))
    if with_glass:a.glass([0.,0.,.0005])
    a.collar([0.,0.,c.contact_z+c.pitch*psi/360.+raise_by],Rz(psi))
    return a.compile()
def status(a):
    d=a.d;m=a.m;v=d.body('collar');rot=Rot.from_matrix(v.xmat.reshape(3,3))
    return np.r_[d.time*1.e3,v.xpos*1.e3,rot.as_euler('XYZ',degrees=True),d.ncon,1.e6*d.contact.dist.min(initial=0.),max(d.solver_niter)]
def test(c,psi=-300.,dz=.014):
    t=perf_counter();u=coupon(c,psi,dz)
    print('compiled',u.m.ngeom,u.m.nmeshface,round(perf_counter()-t,3),status(u).round(4),flush=True)
    for steps in (10,90,300,600,2000):
        t=perf_counter();mj.mj_step(u.m,u.d,nstep=steps);wall=perf_counter()-t
        print(round(wall*1.e6/steps,3),'us',status(u).round(5),flush=True)
    print('lens',u.d.body('lens').xpos*1000.,'velocity',u.d.qvel[-6:],flush=True)
if __name__=='__main__':test(Optic(**json.loads(sys.argv[1])if len(sys.argv)>1 else{}),*map(float,sys.argv[2:]))
