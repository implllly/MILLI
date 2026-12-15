"""Metric NBR O-ring. SI inside constitutive code, sizes and placement in millimetres."""
from dataclasses import dataclass,asdict,replace
import json,math,hashlib,sys
from pathlib import Path
import ctypes as ct
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import mujoco as mj
OUT=Path('experiments/pistongland')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
@dataclass(frozen=True)
class Rubber:
    n:int=40
    ID:float=25.
    diameter:float=2.50
    c10:float=.43
    c01:float=.41
    density:float=1190.
    loss:float=10.
    contraction:float=1.
    factor:float=.889
    reach:float=1.225
    @property
    def r0(self):return self.diameter*.5
    @property
    def R(self):return self.ID*.5+self.r0
    @property
    def length(self):return math.tau*self.R
    @property
    def arc(self):return self.length/self.n
    @property
    def chord(self):return 2.*self.R*np.sin(np.pi/self.n)
    @property
    def section(self):return math.pi*self.r0**2
    @property
    def mass(self):return self.density*self.length*self.section*1.e-9
    @property
    def shear(self):return 2.*(self.c10+self.c01)
    @property
    def theta(self):return np.arange(self.n)*math.tau/self.n
    @property
    def params(self):return np.array([self.R*.001,self.r0*.001,self.c10*1.e6,self.c01*1.e6,self.loss*1.e-6,self.contraction,self.factor])
    def extension(self,x):
        return 2.*self.section*(self.c10+self.c01/x)*(x-1./x**2)
    def extension_energy(self,x):
        return .001*self.section*self.length*(self.c10*(x**2+2./x-3.)+self.c01*(2.*x+1./x**2-3.))
    def guard(self):
        assert 20<=self.n<=80 and 21.<self.ID<31. and 2.<self.diameter<3.5
        assert self.c01>0. and self.c10>0. and self.loss>=0. and 0.<=self.contraction<=1.
        assert 0.<self.factor<=1. and 1.<self.reach<1.4
    def rest(self,stretch=1.,phase=0.):
        a=self.theta+phase
        return np.c_[self.R*stretch*.001*np.stack([np.cos(a),np.sin(a)],-1),np.zeros(self.n),np.cos(a*.5),np.zeros((self.n,2)),np.sin(a*.5)]
labels=('extension_J','shear_J','bending_J','torsion_J','power_W','lambda_min','lambda_max','shear2','angle2','twist2','max_T_N',
        'speed2','spin2','smallest_m','largest_m')
def rot(q):return Rot.from_quat(q[:,[4,5,6,3]])
def put(q,R):q[:,3:7]=np.roll(R.as_quat(),1,axis=1)
class Rod:
    def __init__(self,c):
        c.guard()
        self.c=c;self.params=c.params
        self.fn=ct.CDLL(str((OUT/'test_rod.so').resolve())).predict
        self.fn.argtypes=[ct.c_int]+[ct.c_void_p]*7;self.fn.restype=ct.c_int
    def __call__(self,q,v=None):
        n=self.c.n
        if v is None:v=np.zeros((n,6))
        s,f,edge,r=np.empty(15),np.empty((n,6)),np.empty(n),np.empty(n)
        assert q.shape==(n,7)and v.shape==f.shape
        assert all(x.dtype==np.float64 and x.flags['C_CONTIGUOUS']for x in (q,v))
        status=self.fn(n,*(x.ctypes.data for x in (self.params,q,v,f,s,edge,r)))
        if status:raise ArithmeticError('strain guard')
        return dict(zip(labels,s)),f,edge,r
    def potential(self,q):
        d=self(q)[0]
        return sum(d[k]for k in labels[:4])
def energy_test(c):
    rng=np.random.default_rng(26811+c.n)
    rod=Rod(c);q=c.rest(1.113,.013)
    q[:,:3]+=rng.normal(size=(c.n,3))*6.e-5
    put(q,rot(q)*Rot.from_rotvec(rng.normal(0.,.081,(c.n,3))))
    v=rng.normal(size=(c.n,6));v[:,3:]*=371.
    s,f,*_=rod(q);R=rot(q)
    # Central differences in the same tangent convention as MuJoCo.
    m=mj.MjModel.from_xml_string('<mujoco><worldbody>'+('<body><freejoint/><geom type="sphere" size=".01"/></body>'*c.n)+'</worldbody></mujoco>')
    numerical=np.empty_like(f)
    for j in range(f.size):
        dx=2.e-9 if j%6<3 else 1.e-6
        a,b=q.copy(),q.copy()
        vel=np.zeros_like(f);vel.flat[j]=1.
        mj.mj_integratePos(m,a.ravel(),vel.ravel(),dx)
        mj.mj_integratePos(m,b.ravel(),vel.ravel(),-dx)
        numerical.flat[j]=(rod.potential(a)-rod.potential(b))/(2.*dx)
    scale=np.array([1.]*3+[1000.]*3)
    err=float(np.max(np.abs((numerical+f)*scale)))
    assert err<1.e-6,err
    s1,f1,*_=rod(q,v)
    moment=np.linalg.norm((np.cross(q[:,:3],f1[:,:3])+R.apply(f1[:,3:])).sum(0))
    resultant=np.linalg.norm(f1[:,:3].sum(0))
    power_error=abs(((f1-f)*v).sum()+s1['power_W'])
    assert moment<1.e-11 and resultant<1.e-9 and power_error<1.e-10 and s1['power_W']>0.
    # Rigid frame and angular velocity field.
    B=Rot.from_rotvec([.34,.63,-1.88]);w=np.array([50.,60.,-80.]);qp=q.copy()
    qp[:,:3]=B.apply(q[:,:3])+[.29,-.407,.374];put(qp,B*R)
    vel=np.c_[np.cross(w,qp[:,:3])+[.57,-.38,.114],rot(qp).inv().apply(w)]
    sr,fr,*_=rod(qp,vel)
    equiv=np.abs((fr-np.c_[B.apply(f[:,:3]),f[:,3:]])*scale).max()
    assert equiv<1.e-8 and sr['power_W']<1.e-18
    return dict(components=c.n*6,derivative_equiv_N=err,net_N=resultant,net_Nm=moment,
                dissipation_W=s1['power_W'],power_error_W=power_error,rigid_equiv_N=equiv,rigid_W=sr['power_W'])
def symmetry(c):
    rod=Rod(c);arr=[]
    for x in (.95,1.,1.032,1.047,1.08,1.12,1.18,1.20,1.26):
        q=c.rest(x);s,f,edge,r=rod(q);unit=q[:,:3]/(c.R*x*.001)
        # Project all internal forces onto the analytic radial mode.
        force=-np.sum(f[:,:3]*unit)/(math.tau)
        assert abs(force-c.extension(x))<1.e-9
        assert abs(rod.potential(q)-c.extension_energy(x))<1.e-11
        assert max(abs(x-edge))<1.e-10
        assert max(abs(r*r*x-(c.r0*.001)**2))<1.e-14
        arr.append(dict(stretch=x,tension_N=force,analytic_N=c.extension(x),energy_J=rod.potential(q),radius_mm=r[0]*1.e3))
    return arr
if __name__=='__main__':
    evidence=[]
    for n in [24,32,40,48,56,64]:
        c=Rubber(n=n);record=dict(c=asdict(c),gradient=energy_test(c),uniform=symmetry(c))
        evidence.append(record)
        print(n,record['gradient'],flush=True)
    with (OUT/sys.argv[1]).open('x')as f:json.dump(dict(test=evidence,source={k:sha(k)for k in ('pistongland/compound.py','pistongland/rod.hpp','pistongland/test_rod.cpp','experiments/pistongland/test_rod.so')}),f,indent=2)
