"""Insertion frame in mm. +x enters, z above PCB, origin below the back stop."""
from dataclasses import dataclass,asdict,replace
import numpy as np,math
from scipy.spatial.transform import Rotation as Rot

SLOT=2.94;REAR=80.;WIDTH=22.;KEY=-6.125
def pinlist(which='M'):
    skip={'M':range(59,67),'B':range(12,20),'BM':[*range(12,20),*range(59,67)],'none':()}[which]
    for n in range(1,76):
        if n not in skip:yield n,(38-n)*.25,1 if n%2 else -1
PINS=list(pinlist())
assert len(PINS)==67 and len([i for i in PINS if i[2]==1])==34
LOWER=[(-4.25,2.48),(-1.755,2.48),(-1.75,2.375),(-1.25,2.04),(-.8,2.04),(0.,2.48)]
UPPER=[(-1.99,3.718),(-1.442,3.40),(.091,3.40)]
FLOOR=[(u,v)for u,v in zip(LOWER,LOWER[1:])]
CAP=[(u,v)for u,v in zip(UPPER,UPPER[1:])]
def Ry(p):return Rot.from_euler('y',p,degrees=True).as_matrix()
def Rz(p):return Rot.from_euler('z',p,degrees=True).as_matrix()
def axis(p):return Ry(p)[:,0]
def front(p,r=1.):
    # Local +X is always the leading edge, also when the populated face is inverted.
    return [(-4.,-.4*r),(-.3,-.4*r),(0.,.3*math.tan(math.radians(20))-.4*r),
            (0.,.4*r-.3*math.tan(math.radians(20))),(-.3,.4*r),(-4.,.4*r)]
@dataclass(frozen=True)
class Design:
    step:float=25.
    tau:float=98.
    width:float=22.
    thickness:float=.80
    plated:float=.022
    key:str='M'
    slot:float=20.15
    edge:float=19.85
    opening:float=1.20
    rear_r:float=1.75
    peg_w:float=1.10
    missing:int=-1
    roll:bool=False
    force:float=.94
    mu:float=.17
    offset:float=0.
    rack_z:float=2.548
    board_mass:float=.00572
    cam_z:float=3.276
    cam_rate:float=1.8
    swing:float=110.
    open:float=116.
    tool:float=.92
    source:tuple=(-12.,44.,4.9)
    X:float=398.
    Y:float=-45.
    Z:float=45.
    yaw:float=-49.
    grip:float=35.
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    @property
    def R(self):return Rz(self.yaw)
    def world(self,u):return self.at+self.R@np.array(u)
    @property
    def pivot(self):return np.array([-80.055,self.offset,0.])
    @property
    def side(self):return -1 if self.roll else 1
    def check(self):
        assert self.key in ('M','B','BM','none')and 0.6<=self.thickness<=1.
        assert 5.<=self.step<=50. and 20.<=self.tau<=480.
        assert 1.04<=self.opening<=1.42 and 0<self.plated<.060
        assert .2<self.force<3. and 0<self.tool<1.5
        assert self.missing==-1 or self.missing in [n for n,_,_ in PINS]
        assert 1.45<self.rear_r<2.1 and self.slot>19.
