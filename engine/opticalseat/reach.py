"""Kinematic screening in optical fixture coordinates. Millimetres and degrees."""
import math,numpy as np
from dataclasses import dataclass,replace,asdict
from springwire.layout import Arms,dual,TCP_AXES
from edgekey.form import Rz,Ry
from scipy.spatial.transform import Rotation as Rot
from itertools import product
@dataclass(frozen=True)
class Datum:
    X:float=416.
    Y:float=6.
    Z:float=85.
    yaw:float=90.
    ltheta:float=19.
    rtheta:float=-24.
    lsign:int=-1
    rsign:int=1
    left:tuple=(5.14,0.,16.7)
    right:tuple=(-8.,0.,27.)
    stage:tuple=(99.,1.,6.)
    parked:tuple=(-100.,2.,7.)
    roof:float=27.
    @property
    def Rm(self):return Rz(self.yaw)
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    def world(self,q):return self.Rm@np.array(q)+self.at
    def local(self,v):return (np.asarray(v)*1.e3-self.at)@self.Rm
    def arm_shift(self,j):return np.array(self.right if j else self.left)
    def orient(self,j):
        a,b=(self.rtheta,self.rsign)if j else(self.ltheta,self.lsign)
        return self.Rm@Ry(a)@np.diag([-b,b,-1.])
    def startyaw(self,j):
        s=self.rsign if j else self.lsign
        return ((self.yaw-180.*(s<0))+180.)%360.-180.
class Frame:
    """Tool axis may be skew to the wrist, always rotate rigidly about the tool."""
    def __init__(self,c,spin=0.):
        self.c=c;self.spin=spin;self.A=Rz(spin)if spin else np.eye(3)
    def offset(self,j):return self.A@self.c.arm_shift(j)
    def orient(self,j):return self.c.Rm@self.A@self.c.Rm.T@self.c.orient(j)
    def world(self,q):return self.c.world(q)
    def startyaw(self,j):return math.radians((self.c.startyaw(j)+self.spin+180.)%360.-180.)
def reach(r,c,j):
    s=r.servo[j];q=None;out=[]
    src=np.array(c.parked if j else c.stage)
    for pt in [src+[0.,0.,16.],src,[*src[:2],c.roof],[*src[:2]*.5,c.roof],[0.,0.,c.roof],[0.,0.,2.],[0.,0.,-.1]]:
        q=r.one(Frame(c),j,np.r_[pt,25.],q)
        out.append(q[:6])
    return np.minimum(out-s.low,s.high-out).min(),q
def swing(r,c,q,sign,x=0.,y=0.,z=2.):
    s=r.servo[1];m0=0
    for t in range(2,153,2):
        try:candidate=r.one(Frame(c,t*sign),1,np.r_[x,y,z,17.],q)
        except (ValueError,ArithmeticError):break
        if np.max(abs(candidate[:6]-q[:6]))>.11 or min((candidate[:6]-s.low).min(),(s.high-candidate[:6]).min())<.053:break
        q=candidate;m0=t
    return m0
def measure(c,r):
    ml,_=reach(r,c,0)
    mr,q=reach(r,c,1)
    a=swing(r,c,q,-1);b=swing(r,c,q,1)
    return (a+b,a,b,round(ml,3),round(mr,3))
def scan():
    r=Arms();rows=[]
    for X,tilt,offset,sgn in product((385.,399.,421.,439.,458.),(-42.,-30.,-17.,-8.,0.),(-5.,-18.),(1,-1)):
        c=Datum(X=X,rtheta=tilt,right=(offset,0.,27.),rsign=sgn)
        try:s=measure(c,r)
        except (ValueError,ArithmeticError):continue
        rows.append((s,(X,tilt,offset,sgn)))
    print(len(rows))
    for q in sorted(rows,reverse=True)[:12]:print(q)
if __name__=='__main__':scan()
