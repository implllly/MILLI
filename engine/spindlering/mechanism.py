"""Two independent linear inputs drive the expanding pins through elastic reductions.
The benchmark will attach the passive sliders to the stock right-hand finger joints.
"""
from .shape import *
from ethernet.mechanics import Structure,body,node,xml,mj,mm
from flexlock.fixture import inertia
from edgekey.geometry import addrot
from scipy.spatial.transform import Rotation as Rot
BAND,LUG,PIN,LAND,TRAY,SHAFT,GROOVE,LIP,SHOULDER,INNER,OUTER,SEAL,MAT,PAD,FEED,LEFT,RIGHT,FRAME,TOP,IDLE=(1<<i for i in range(20))
BLOCK=BAND|LUG;TOOLS=PIN|LAND;SPINDLE=SHAFT|GROOVE|LIP|SHOULDER|TOP
RACE=INNER|OUTER|SEAL
REST=TRAY|FEED|MAT|FRAME
ARMS=LEFT|RIGHT|PAD|IDLE
@dataclass(frozen=True)
class Gear(Band):
    step:float=10.
    tau:float=43.
    share:float=1.e-11
    damp:float=58.
    interface:float=.32
    side_mu:float=.096
    strip_mu:float=.097
    rack_k:float=1.6e6
    rack_c:float=22.
    ratio:float=5.
    housing:float=.62
    tip:float=.857
    tip_base:float=-.425
    pad_z:float=.686
    limit:float=5.757
    shaft:float=9.986
    groove:float=9.496
    axial:float=1.30
    seat:float=.096
    extension:float=2.57
    chamfer:float=.654
    pin_angle:float=0.
    lips:bool=True
    pin_fingers:bool=True
    @property
    def q0(self):return (self.lug_y-self.housing)*self.ratio
    @property
    def axis(self):return np.r_[45.,0.,0.]
    @property
    def gap_z(self):return -self.axial*.5
    @property
    def lower(self):return self.gap_z-self.seat-12.
    @property
    def upper(self):return self.axial*.5+self.extension
    def validate(self):
        super().validate()
        assert self.step>0. and self.damp>0. and 0.<self.groove<self.shaft and 3.<=self.ratio<=7.
        assert self.tip<self.bore and self.tip_base>-.63 and self.pad_z>self.t/2.
        assert self.extension-self.chamfer>1.51 and self.q0<24.
def top_edge(c):return c.axial/2.
def finger(sign):return 'p' if sign==1 else 'm'
def link_name(sign,i):return 'cheek'+finger(sign)+str(i) if i else 'crown'
class Die(Structure):
    def __init__(self,c,root=None):
        c.validate();self.c=c
        super().__init__(c.step,root=root,stiff=max(c.tau,c.step*2.15)*1.e-6)
        self.root.set('model','DSH-20 external retaining ring')
        self.root.find('option').attrib.update(tolerance='3e-11',impratio='20',iterations='65',ccd_iterations='80',ccd_tolerance='7.e-12',jacobian='dense')
        self.tend=self.root.find('tendon')
        if self.tend is None:self.tend=node(self.root,'tendon')
    def geom(self,p,name,ty,cat,mask,mu=.22,**kw):
        u=super().geom(p,name,ty,cat,mask,mu,**kw)
        if cat in (BAND,LUG,SPINDLE,LIP,GROOVE,TOP,SHAFT,SHOULDER):
            u.set('solimp','.968 .9995 .000017 .55 2')
        if cat in (PIN,LAND):
            u.set('priority','2');u.set('solimp','.978 .99977 .000012 .52 2')
        return u
    def metal(self,obj,g,i,s):
        c=self.c;n=link_name(s,i)
        polys=parts(c,i,s)
        mass0,x,I=mass(c,polys)
        node(obj,'inertial',pos=mm(x),mass=mass0,fullinertia=I)
        for j,poly in enumerate(polys):
            p=[(x,y,z)for x,y in poly for z in (-.5*c.t,.5*c.t)]
            self.prism(obj,n+'_'+str(j),p,LUG if i==c.n else BAND,SPINDLE|RACE|TOOLS|REST|ARMS,c.strip_mu)
    def ring(self,at,Q=None):
        c=self.c
        crown=body(self.w,'crown',at)
        if Q is not None:addrot(crown,Q)
        node(crown,'freejoint',name='ring')
        self.metal(crown,c,0,1)
        for sign in (1,-1):
            last=crown
            for j,(center,K)in enumerate(zip(c.hinge(),c.K()),1):
                n=link_name(sign,j);t=body(last,n)
                node(t,'joint',type='hinge',name='arc'+finger(sign)+str(j),pos=mm([center[0],center[1]*sign,0]),axis=(0.,0.,-sign),
                     stiffness=K,damping=K*c.damp*1.e-6,armature=c.share)
                self.metal(t,c,j,sign)
                if j==c.n:node(t,'site',name='eye'+finger(sign),size=.00023,pos=mm([c.eye[0],c.eye[1]*sign,0.]))
                last=t
    def shaft(self,p):
        c=self.c
        def cyl(n,r,h1,h2,cat):
            self.geom(p,n,'cylinder',cat,TOOLS|BLOCK|RACE|ARMS,c.side_mu,pos=mm([0.,0.,.5*(h1+h2)]),size=mm([r,(h2-h1)*.5]))
        cyl('journal',c.shaft,c.lower-.012,c.gap_z,SHAFT)
        cyl('channel',c.groove,c.gap_z,top_edge(c),GROOVE)
        y=c.upper-c.chamfer
        if c.lips:
            cyl('retaining_lip',c.shaft,top_edge(c),y,LIP)
            # An exact cylindrical land covers the conformal fit. The lead-in is independently tessellated.
            pts=[]
            for h,r in [(y,c.shaft),(c.upper,c.shaft-c.chamfer)]:
                for j in range(96):
                    a=j*math.tau/96.;pts.append((math.cos(a)*r,math.sin(a)*r,h))
            self.prism(p,'pilot',pts,TOP,ARMS|TOOLS|BLOCK|RACE,c.side_mu)
        cyl('shoulder',12.94,c.lower-7.,c.lower,SHOULDER)
    def supports(self,base):
        c=self.c
        for j,a in enumerate((0.,2.063,-2.063)):
            x,y=10.23*unit(a);r=.784
            self.geom(base,'rest'+str(j),'cylinder',TRAY,BLOCK|RACE|ARMS|TOOLS,.185,
                 pos=mm([x,y,-2.31-c.t*.5]),size=mm([r,2.31]))
    def tips(self,t,fingers):
        # Frame t is at the midpoint of the free lug holes.
        c=self.c
        for j,sign in enumerate((1,-1)):
            k=finger(sign)
            l=body(t,'pin'+k,[0.,sign*c.housing,0.])
            inertia(l,.0074,[-7.,0.,11.72],19.,4.,24.)
            node(l,'joint',name='gear'+k,type='slide',axis=(0.,sign,0.),damping=.063,limited='true',
                 range=mm([2.12-c.housing,c.limit-c.housing]),solreflimit=(.000041,1.),solimplimit=(.94,.999,.00001,.5,2.))
            node(l,'site',name='tip'+k,size=.00015)
            f=node(self.tend,'fixed',name='rack'+k,stiffness=c.rack_k,damping=c.rack_c,springlength=0.)
            node(f,'joint',joint='gear'+k,coef=1.)
            node(f,'joint',joint=fingers[j],coef=-1./c.ratio)
            mask=SPINDLE|RACE|BLOCK|REST|LEFT|PAD
            hi=c.pad_z+1.83
            if c.pin_fingers:
                self.geom(l,'peg'+k,'cylinder',PIN,mask,c.interface,
                    pos=mm([0.,0.,.5*(hi+c.tip_base)]),size=mm([c.tip,.5*(hi-c.tip_base)]))
            # Annular clearance remains even when the shaft projects through the tool opening.
            self.box(l,'flat'+k,[-4.57,-1.325,c.pad_z],[-.883,1.325,hi],LAND,mask,.167)
            self.box(l,'boss'+k,[-3.52,-1.76,hi-.228],[.248,1.76,hi+2.138],LAND,mask,.164)
            self.box(l,'stem'+k,[-14.283,-1.79,hi+.338],[-1.141,1.79,hi+8.7],LAND,mask,.218)
        return t
def home(c,d):
    for s in (1,-1):
        k=finger(s)
        d.joint('gear'+k).qpos[:]=(c.lug_y-c.housing)*.001
