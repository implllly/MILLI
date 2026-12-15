"""Engineering proxy geometry for bench measurements. Units are millimetres at the API, SI in MuJoCo.
Each convex sector of a thin stamped rim is its own contact piece. Never convexify a socket cavity.
"""
from .datums import C,A,CATALOG,ROOT
from ethernet.mechanics import Structure,node,body,mm,xml
import numpy as np
import mujoco as mj
from dataclasses import dataclass,asdict,replace
import math,sys,time
# contype bits compatible with the robot fixtures; split retention and signal contacts.
OUTER=1;MALE=2;LEAF=4;LAND=8;LATCH=16;ROBOT=32;WIRE=64;BOARD=128;OTHER=256
RIDGE=2048;INSERT=4096;PLASTIC=8192;GROUND=16384
ENV=ROBOT|WIRE|BOARD|OTHER
@dataclass(frozen=True)
class Build:
    part:str='c'
    step_us:float=25.
    arc:int=12
    latch_n_mm:float=13.
    leaf_n_mm:float=1.7
    shield_n_mm:float=1.7
    latch_mu:float=.18
    signal_mu:float=.19
    shell_mu:float=.21
    pins:bool=True
    latches:bool=True
    tongue:bool=True
    width_offset:float=0.
    height_offset:float=0.
    spring_scale:float=1.
    damping:float=.39
    armature:float=0.000024
    tau_us:float=68.
    impedance:float=.959
    continuous:bool=False
    @property
    def spec(self):return CATALOG[self.part]
def rounded(w,h,r,n):
    assert r<=min(w,h)/2+1e-8 and r>0
    xy=[]
    for j in range(4):
        y=(w/2-r)*(1 if j in (0,3)else -1)
        z=(h/2-r)*(1 if j in (0,1)else -1)
        for th in np.linspace(j*np.pi/2,(j+1)*np.pi/2,n+1):
            v=[y+r*np.cos(th),z+r*np.sin(th)]
            if not xy or np.linalg.norm(np.subtract(xy[-1],v))>.00001:xy.append(v)
    if np.linalg.norm(np.subtract(xy[0],xy[-1]))<.00001:xy.pop()
    return np.array(xy)
def ring(w,h,r,n,t):
    return rounded(w+2*t,h+2*t,r+t,n)
class Model(Structure):
    def __init__(self,c,root=None):
        self.c=c;self.p=c.spec
        super().__init__(c.step_us,root=root,stiff=max(c.tau_us*1e-6,2.35*c.step_us*1e-6))
        self.root.set('model','USB interface test')
        self.root.find('option').attrib.update(iterations='80',tolerance='1e-10',ccd_tolerance='1e-10',impratio='5')
    def geom(self,parent,name,kind,cat,mask,mu=.19,**kw):
        f=super().geom(parent,name,kind,cat,mask,mu,**kw)
        if self.c.impedance!=.959:
            f.set('solimp',f'{self.c.impedance:.7f} .9999 .000018 .5 2')
        return f
    def tube(self,p,name,w,h,r,n,profile,cat,mask,mu):
        # Each station consists of an axial coordinate and radial offsets for inner/outer loops.
        for j,((x0,in0,out0),(x1,in1,out1))in enumerate(zip(profile,profile[1:])):
            contour=[(x,ring(w,h,r,n,t))for x,t in [(x0,in0),(x0,out0),(x1,in1),(x1,out1)]]
            m=len(contour[0][1]);assert all(len(v)==m for _,v in contour)
            for i in range(m):
                poly=[(x,*v[k])for x,v in contour for k in [i,(i+1)%m]]
                self.prism(p,'%s_%d_%02d'%(name,j,i),poly,cat,mask,mu)
    def spring(self,p,name,xyz,axis,rate,max_mm=.65):
        c=self.c
        e=body(p,name,xyz)
        f=c.armature
        node(e,'inertial',pos=(0,0,0),mass=f,diaginertia=(1.1e-10,1.3e-10,1.3e-10))
        k=1000*rate*c.spring_scale
        node(e,'joint',name=name+'_travel',type='slide',axis=axis,limited='true',
             range=mm([-.09,max_mm]),solreflimit=(.00016,1.),stiffness=k,damping=2*c.damping*math.sqrt(k*f))
        return e
    def section(self,p,name,xy,z,cat,other,mu):
        self.prism(p,name,[(x,y,t)for t in z for x,y in xy],cat,other,mu)
    def side(self,p,name,xz,ys,cat,other,mu):
        self.prism(p,name,[(x,t,z)for t in ys for x,z in xz],cat,other,mu)
def add_inertia(b,mass,l,w,h):
    v=mm([l,w,h])**2
    node(b,'inertial',pos=mm([-l*.48,0.,0.]),mass=mass,diaginertia=mass*(v.sum()-v)/12.)
