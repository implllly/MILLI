"""Short black PUR sensor-cable branch. Geometry in mm; material constants and contacts in SI."""
from dataclasses import dataclass,asdict,replace
from pathlib import Path
from time import perf_counter
import json,hashlib,math,ctypes as ct,sys
from xml.etree import ElementTree as ET
from scipy.spatial.transform import Rotation as Rot
import numpy as np
import mujoco as mj
from pistongland.model import mm,create,attr
OUT=Path('experiments/wirepath')
STORE=OUT/'runs'
def digest(s):return hashlib.sha256(s).hexdigest()
def sha(path):return digest(Path(path).read_bytes())
def quat(a):return np.roll(Rot.from_matrix(a).as_quat(),1)
@dataclass(frozen=True)
class Strand:
    n:int=36
    length:float=288.
    diameter:float=3.60
    kg_per_m:float=.018
    # Bend and torsion are design points for a study, not calibrated product values.
    EI:float=.00024
    ratio:float=.69
    loss:float=.00065
    step:float=50.
    gravity:float=9.81
    jacket:float=.375
    tau:float=272.
    @property
    def dt(self):return self.step*1.e-6
    @property
    def h(self):return self.length/self.n
    @property
    def r(self):return self.diameter*.5
    @property
    def parameters(self):return np.array([self.h*.001,self.EI,self.EI*self.ratio])
    def check(self):
        assert 5<=self.n<=72 and self.h>=self.diameter*1.01
        assert .00001<self.EI<.002 and .2<self.ratio<=1.5 and self.kg_per_m>.005
        assert 2.<=self.step<=self.tau*.5 and abs(.001/self.dt-round(.001/self.dt))<1.e-8
        assert 2.9<self.diameter<4.2 and self.loss>=0.
def configure(c,root):
    c.check()
    opt=root.find('option')
    if opt is None:opt=create(root,'option')
    opt.attrib.update(timestep=attr(c.dt),integrator='implicitfast',cone='elliptic',solver='Newton',
        iterations='40',tolerance='1e-11',gravity=attr([0.,0.,-c.gravity]),jacobian='sparse',impratio='3')
    flags=opt.find('flag')
    if flags is None:flags=create(opt,'flag')
    flags.set('multiccd','disable')
def chain(c,frame,add=None):
    # The supplied frame is the physical junction fairlead. Rotation is relative to its +x axis.
    a=c.h*.001;r=c.r*.001;m=a*c.kg_per_m;rho=.5*m*r*r;J=m*(a*a+3.*r*r)/12.
    p=frame
    for i in range(c.n):
        name='span'+str(i)
        p=create(p,'body',name=name,pos=[a if i else 0.,0.,0.])
        create(p,'joint',name='flex'+str(i),type='ball',damping=c.EI*c.loss/a*(1. if i else 2.))
        create(p,'inertial',pos=[.5*a,0.,0.],mass=m,diaginertia=[rho,J,J])
        if add is not None:add(i,p)
    create(p,'site',name='distal',pos=[a,0.,0.],size=.00015)
    return p
def cantilever(c):
    root=ET.Element('mujoco',model='free cable from a clamped outlet')
    create(root,'compiler',angle='radian')
    configure(c,root)
    chain(c,create(root,'worldbody'))
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    assert m.nq==4*c.n and m.nv==3*c.n and m.nu==0
    return m,mj.MjData(m)
class Elastic:
    def __init__(self,c):
        self.c=c
        self.lib=ct.CDLL(str((OUT/'elastic.so').resolve()))
        self.force=self.lib.force_test
        self.force.argtypes=[ct.c_int]+[ct.c_void_p]*5;self.force.restype=ct.c_int
        self.advance=self.lib.integrate_beam
        self.advance.argtypes=[ct.c_void_p]*2+[ct.c_int,ct.c_void_p,ct.c_int,ct.c_void_p];self.advance.restype=ct.c_int
        self.par=c.parameters
    def response(self,q,v):
        t=np.zeros(3*self.c.n);s=np.zeros(6)
        assert q.shape==(self.c.n*4,)and v.shape==t.shape
        assert all(x.flags['C_CONTIGUOUS']and x.dtype==np.float64 for x in (q,v))
        ret=self.force(self.c.n,*[a.ctypes.data for a in (self.par,q,v,t,s)])
        if ret:raise ValueError('material law')
        return t,s
    def simulate(self,m,d,time):
        n=round(time/self.c.dt);x=np.empty((n,10))
        r=self.advance(m._address,d._address,self.c.n,self.par.ctypes.data,n,x.ctypes.data)
        if r or d.warning.number.sum():raise ArithmeticError((r,d.time,d.warning.number))
        assert not d.qfrc_applied.any()
        return x
