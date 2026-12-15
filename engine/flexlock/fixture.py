"""A 12-way FFC commissioning fixture. SI engine, millimetre design coordinates."""
from dataclasses import dataclass,asdict
import math, numpy as np, mujoco as mj
from scipy.spatial.transform import Rotation
from ethernet.mechanics import Structure,node,body,mm,xml
BASE,CAM,TIP,SHOE,STRIP,TOOL,FLEX,FINGER,NEAR=(1,2,4,8,16,32,64,128,256)
CABLE=SHOE|STRIP|FLEX
ENV=BASE|CAM|TIP
PIN_Y=np.arange(12)*.5-2.75
PIVOT=np.array([2.,0.,1.35])
def rad(angle):return math.radians(angle)
def orbit(angle,v):
    return PIVOT+Rotation.from_euler('y',angle,degrees=True).apply(v)
@dataclass(frozen=True)
class Spec:
    step:float=20.
    tau:float=60.
    width:float=6.50
    throat:float=6.57
    thickness:float=.295
    plate:float=.035
    exposed:float=3.65
    reinforced:float=11.2
    travel:float=2.
    pressure:float=.885
    spring:float=1.0
    preload:float=.682
    cam:float=4.4
    damping:float=1.25e-5
    friction:float=.29
    lift:float=94.
    lower:float=.752
    root:float=-5.
    bias:float=0.
    yaw:float=0.
    reverse:bool=False
    missing:int=-1
    beams:int=7
    segment:float=5.4
    EI:float=4.e-6
    twist:float=1.4e-6
    grip:float=8.8
    open_gap:float=.47
    @property
    def z(self):return self.lower+self.thickness/2
    def check(self):
        assert self.width>5.9 and self.throat>6.4 and self.thickness>=.25 and self.thickness<=.35
        assert .1<self.plate*10<.5 and self.reinforced>self.grip+1.55 and 1<=self.beams<=40
        assert 3.125<=self.step<=30 and self.missing in range(-1,12)
def inertia(p,m,center,L,W,H):
    v=mm([L,W,H])**2
    return node(p,'inertial',mass=m,pos=mm(center),diaginertia=m*(v.sum()-v)/12.)
class Fixture(Structure):
 def __init__(self,c,root=None):
    c.check();self.c=c
    super().__init__(c.step,root=root,stiff=max(c.tau,2.4*c.step)*1.e-6)
    self.root.set('model','FFC under-lever assembly')
    self.root.find('option').attrib.update(iterations='70',tolerance='1e-11',ccd_tolerance='1e-11',impratio='6')
 def geom(self,p,n,ty,cat,other,mu=.25,**kw):
    e=super().geom(p,n,ty,cat,other,mu,**kw)
    e.set('solimp','.968 .9998 .000016 .5 2')
    return e
 def connector(self,p):
    c=self.c;s=c.throat/2;catch=CABLE|FINGER|TOOL|NEAR
    self.box(p,'pcb',[-4.8,-24,-1.6],[35,24,0],BASE,catch,.34)
    self.box(p,'floor',[0,-4.55,0],[2.,4.55,.535],BASE,catch)
    self.box(p,'stop',[c.travel,-3.48,.535],[4.6,3.48,1.107],BASE,catch)
    self.box(p,'bulk',[2.72,-4.55,0],[4.60,4.55,2.0],BASE,catch)
    for j,a in enumerate([-1,1]):
        self.box(p,f'post{j}',[0,4.25*a,0],[2.72,4.55*a,2.0],BASE,catch)
        self.box(p,f'side{j}',[2.53,3.48*a,.02],[2.72,4.25*a,1.99],BASE,catch)
        # Side rails with a tapered entry. Do not count the flange as the opening.
        pts=[(0,a*(s+.122)),(.37,a*s),(2.,a*s),(2.,4.25*a),(0.,4.25*a)]
        self.prism(p,'guide%d'%j,[(x,y,z)for z in (.535,.852)for x,y in pts],BASE,catch,.245)
        self.box(p,f'ankle{j}',[.08,a*4.50,0],[2.04,a*5.05,.20],BASE,catch)
    for i,y in enumerate(PIN_Y):
        self.box(p,'tail%02d'%i,[4.5,y-.115,0],[5.40,y+.115,.19],BASE,catch)
        if c.missing==i:continue
        b=body(p,'spring%02d'%i,[1.125,y,c.preload-.137])
        inertia(b,6.8e-6,[0,0,0],1.7,.255,.26)
        k=1000*c.spring
        node(b,'joint',name='deflect%02d'%i,type='slide',axis=(0,0,-1),limited='true',
             range=mm([-.05,.165]),solreflimit=(.00012,1.),stiffness=k,damping=1.02*math.sqrt(6.8e-6*k))
        self.geom(b,'crown%02d'%i,'capsule',TIP,CABLE|TOOL|FINGER|NEAR,c.friction,
             fromto=mm([0,-.029,0,0,.029,0]),size=mm([.137]))
    lid=body(p,'lever',PIVOT)
    inertia(lid,3.55e-5,[-1.44,0,.116],3.05,8.31,1.11)
    node(lid,'joint',type='hinge',name='swing',axis=(0,1,0),range=[0,rad(c.lift)],
         damping=c.damping,armature=1.3e-10,solreflimit=(.00018,1.),solimplimit=(.995,.9999,.003))
    # Lower pressure ridge above pin crowns. Front lifting overhang stays clear of the cable.
    def cap(n,points,half=3.30):
        self.prism(lid,n,[np.array([x,y,z])-PIVOT for x,z in points for y in (-half,half)],CAM,catch,c.friction)
    cap('handle',[(-1,1.055),(-.90,.985),(.38,.985),(.38,1.98),(-.71,2.),(-.9,1.936),(-1.,1.78)])
    cap('top',[(.38,1.008),(1.97,1.05),(1.97,1.70),(.38,1.98)])
    cap('cam',[(.77,1.06),(.88,c.pressure+.026),(.99,c.pressure),(1.284,c.pressure),(1.39,c.pressure+.034),(1.47,1.06)],3.125)
    links=node(self.root,'tendon')if self.root.find('tendon')is None else self.root.find('tendon')
    for j,a in enumerate([-1,1]):
        self.box(lid,'rib%d'%j,[-2.97,3.305*a,-.431],[-.24,4.185*a,.395],CAM,catch)
        self.geom(lid,'journal%d'%j,'capsule',CAM,catch,fromto=mm([0,3.49*a,0,0,4.032*a,0]),size=mm([.185]))
        p0=orbit(46.,[-.78,0.,0.]);p0[1]=a*3.85
        # Compression spring at each edge. Its line of action crosses the axle only once.
        node(p,'site',name=f'a{j}',pos=mm(p0),size=.00007)
        node(lid,'site',name=f'b{j}',pos=mm([-.48,a*3.85,0]),size=.00007)
        t=node(links,'spatial',name=f'link{j}',width=.00006,springlength=.00116,stiffness=1000*c.cam)
        node(t,'site',site=f'a{j}');node(t,'site',site=f'b{j}')
    return lid
 def ribbon(self,parent,position=None,rotation=None):
    c=self.c;h=c.thickness*.5;w=c.width/2;v=c.reinforced;r=c.segment
    q=Rotation.from_euler('ZYX',[c.yaw,0.,180. if c.reverse else 0.],degrees=True)
    if rotation is not None:q=rotation*q
    pos=[c.root,c.bias,c.z] if position is None else position
    b=node(parent,'body',name='ribbon',quat=np.roll(q.as_quat(),1),pos=mm(pos))
    node(b,'freejoint',name='freeFFC')
    inertia(b,4.52e-5,[-.49*v,0,0],v,c.width,c.thickness)
    masks=ENV|FINGER|TOOL|NEAR|FLEX
    self.box(b,'tab',[-v,-w,-h+c.plate],[0,w,h],SHOE,masks,c.friction)
    self.box(b,'insulation',[-v,-w,-h],[-c.exposed,w,-h+c.plate],SHOE,masks,c.friction)
    for i,y in enumerate(PIN_Y):
        self.box(b,'land%02d'%i,[-c.exposed,y-.15,-h],[0,y+.15,-h+c.plate],STRIP,masks,c.friction)
    chain=b
    for j in range(c.beams):
        chain=body(chain,'pet%02d'%j,[-r if j else -v,0.,0. if j else -.082])
        inertia(chain,.0000133*(r/5.4),[-r*.50,0,0],r,c.width,.145)
        for n,ax,k in [('bend',[0,1,0],c.EI),('twist',[1,0,0],c.twist)]:
            node(chain,'joint',type='hinge',name=n+str(j),axis=ax,range=[-.91,.91],stiffness=k/(r*.001),
                 armature=1.05e-10,damping=2.75e-7,solreflimit=(.0006,1.))
        self.box(chain,'flex%02d'%j,[-r+.022,-w,-.0725],[-.022,w,.0725],FLEX,ENV|FINGER|TOOL|NEAR|SHOE|FLEX,.305)
    return b
 def compile(self):
    return mj.MjModel.from_xml_string(xml.tostring(self.root,encoding='unicode'))
