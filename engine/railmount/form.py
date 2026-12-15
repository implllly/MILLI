"""NS 35/7.5 on a horizontal backplate. Local X across the lips, Y along the rail.
Z=0 is the mounting face of the steel, lengths are in mm. The housing uses an
original outline fit to dimensional data and the manufacturer oblique photo.
"""
from dataclasses import dataclass,asdict,replace
from pathlib import Path
from scipy.spatial.transform import Rotation as Rot
import numpy as np,math,hashlib,json,sys
from edgekey.form import Ry,Rz
from ethernet.mechanics import mj,mm,node,body,xml,Structure
from flexlock.fixture import inertia
from edgekey.geometry import addrot
OUT=Path('experiments/railmount')
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
def textsha(s):return hashlib.sha256(s.encode()).hexdigest()

# Main mould, actuator and indicator, terminal heights. The rail in the
# product photo is not part of the moving relay.
PORTS=((-34.44,15.,'12'),(-27.65,36.25,'14'),(-20.85,57.50,'11'),(28.80,57.50,'A2-'),(35.50,36.25,'A1+'))
TIERS=(
 (-39.,40.,3.6,15.),
 (-37.26,37.63,15.,18.48),
 (-32.15,39.74,18.48,36.25),
 (-30.62,37.61,36.25,39.68),
 (-25.60,32.82,39.68,57.50),
 (-20.12,25.8,57.50,65.08))
# Each polygon is convex and the ends of the ramps are physical surfaces.
HOOK=[(-20.42,.25),(-17.84,.25),(-17.84,-1.09),(-20.42,-3.16)]
TOOTH=[(-20.42,-1.09),(-17.77,-1.09),(-15.51,-1.72),(-15.51,-2.08),(-16.31,-3.16),(-20.42,-3.16)]
# Displacement is outward on the rising cam face. Under the steel, the upper
# taper provides a preloaded normal contact rather than a Boolean detent.
CATCH=[(15.82,-1.33),(17.93,-.46),(19.15,-.46),(19.15,-4.76),(18.40,-4.76),(15.82,-1.65)]
def angle(a):return Ry(-a)
def rotation(c):return c.R@Rz(c.flip*180.)
def transformed(vertices,cen):
    return [tuple(np.array(p)+cen)for p in vertices]
def arc(cx,cz,a,b,r,R,N=12):
    def at(t,s):return (cx+s*math.cos(t),cz+s*math.sin(t))
    ts=np.linspace(math.radians(a),math.radians(b),N+1)
    for u,v in zip(ts,ts[1:]):yield [at(u,r),at(v,r),at(v,R),at(u,R)]
def rail_parts(c):
    """Single continuous-material crown on each side with the specified bend radii."""
    w=c.rail/2;t=c.steel;h=c.rise;d=c.web/2;r=c.radius;R=r+t;f=c.edge
    assert w>d+r+1.6 and h>R*2
    yield 'web',[(-d+R,-h),(d-R,-h),(d-R,t-h),(-d+R,t-h)]
    for k,s in (('L',-1),('R',1)):
        def side(v):return [(s*x,z)for x,z in v]
        for j,a in enumerate(arc(d-R,R-h,-90,0,r,R)):yield k+'b%02d'%j,side(a)
        yield k+'wall',side([(d-t,R-h),(d,R-h),(d,-R),(d-t,-R)])
        for j,a in enumerate(arc(d+r,-R,90,180,r,R)):yield k+'b%02d'%(12+j),side(a)
        yield k+'lip',side([(d+r,0.),(w-f,0.),(w,-f),(w,f-t),(w-f,-t),(d+r,-t)])
@dataclass(frozen=True)
class Design:
    X:float=409.
    Y:float=-17.
    Z:float=21.
    yaw:float=15.
    step:float=50.
    tau:float=194.
    rail:float=35.
    span:float=204.
    rise:float=7.5
    steel:float=1.
    web:float=27.
    radius:float=.8
    edge:float=.062
    source:tuple=(-134.,20.,3.56)
    width:float=6.2
    settle_gap:float=.001
    mass:float=.03106
    rate:float=.94
    damping:float=.84
    mu:float=.16
    bias:float=0.
    travel:float=2.62
    foot:bool=True
    hook:bool=True
    flip:bool=False
    bay:float=0.
    space:float=32.
    grip_x:float=1.66
    grip_z:float=49.55
    cant:float=0.
    pad:float=1.28
    pad_mu:float=.85
    pad_tau:float=530.
    reverse:bool=False
    hand:str='L'
    idle:tuple=(260.,-229.,152.,0.)
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    @property
    def R(self):return Rz(self.yaw)
    def world(self,u):return self.at+self.R@np.asarray(u)
    @property
    def grip(self):return np.array([self.grip_x,0.,self.grip_z])
    def tcp_local(self,u):return np.asarray(u[:3])+angle(u[3])@self.grip
    @property
    def pickup(self):return np.array(self.source)
    @property
    def start(self):return np.r_[self.pickup+[0,0,19.],0.,19.]
    @property
    def park(self):
        point=np.array([275.,183. if self.hand=='L'else-183.,133.])
        return np.r_[self.R.T@(point-self.at)-self.grip,0.,26.]
    def check(self):
        assert self.hand in ('L','R')and self.Z>=self.rise+7.
        assert .0001<=self.settle_gap<=.24
        assert 24.<=self.web<=29. and self.steel>.66 and self.radius>.3 and .01<=self.edge<=.22
        assert 32.<=self.rail<=38. and 6.8<self.rise<=15. and 5.9<=self.width<=6.5
        assert .17<=self.rate<=4.5 and .01<=self.mu<=.65 and .04<=self.travel<=2.74
        assert .02<=self.mass<=.056 and 12.5<=self.step<=100. and 130<=self.tau<=620
        assert 15.<=self.space<=68. and abs(self.bay)<=15. and self.pad>.35
def frame(c,d,world=True):
    j=d.joint('free_base').qpos
    p=j[:3]*1000.;R=Rot.from_quat(np.roll(j[3:],-1)).as_matrix()
    if world:p=c.R.T@(p-c.at);R=c.R.T@R
    return np.r_[p,Rot.from_matrix(R).as_euler('xyz',degrees=True),d.joint('flexure').qpos[0]*1.e3]
