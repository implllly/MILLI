"""External retaining ring. Piecewise planar Euler-Bernoulli flexure, coordinates in mm, angles in radians."""
import math,json,hashlib,sys
from pathlib import Path
from dataclasses import dataclass,replace,asdict
import numpy as np
from scipy.optimize import root,minimize_scalar,brentq
OUT=Path('experiments/spindlering')
def sha(f):return hashlib.sha256(Path(f).read_bytes()).hexdigest()
@dataclass(frozen=True)
class Band:
    n:int=8
    facets:int=5
    radius:float=9.25
    wide:float=2.60
    narrow:float=1.39
    outer:float=4.0
    t:float=1.18
    E:float=210000.
    bore:float=1.
    lug_y:float=2.62
    lug_r:float=11.244
    split:float=.94
    end:float=150.
    power:float=1.
    @property
    def eye(self):return np.array([-math.sqrt(self.lug_r**2-self.lug_y**2),self.lug_y])
    @property
    def pitch(self):return math.radians(self.end)/self.n
    @property
    def nodes(self):return self.pitch*(np.arange(self.n)+.5)
    @property
    def edge(self):return math.acos(-1)+(-math.asin(self.split/(2.*self.radius)))
    def width(self,t):
        return self.narrow+(self.wide-self.narrow)*((1+np.cos(t))*.5)**self.power
    def hinge(self):
        t=self.nodes
        b=self.width(t)
        return unit(t)*(self.radius+.5*b)[:,None]
    def K(self):
        b=self.width(self.nodes)
        L=self.pitch*(self.radius+b*.5)
        return self.E*self.t*b**3/(12.*L)*.001
    def segment(self,i):
        return max(0.,(i-.5)*self.pitch),min(self.edge, ((i+.5)*self.pitch if i<self.n else self.edge))
    def validate(self):
        assert 3<=self.n<=60 and 1<=self.facets<=24 and self.bore<1.25
        assert self.radius>8.92 and 1.3<self.narrow<self.wide<=2.7
        assert self.t>1. and 2.<self.lug_y<3. and self.bore<self.lug_y-self.split*.5-.4
def unit(t):return np.stack((np.cos(t),np.sin(t)),axis=-1)
def Z(t):
    v,w=np.cos(t),np.sin(t)
    return np.stack((v,-w,w,v),axis=-1).reshape(np.shape(t)+(2,2))
def pose(c,q):
    turn=Z(-np.r_[0.,np.cumsum(q)])
    n=c.hinge()
    d=np.einsum('ijk,ik->ij',turn[:-1]-turn[1:],n)
    return np.vstack((np.zeros(2),d.cumsum(0))),turn
def positions(c,q):
    p,r=pose(c,q)
    return p[-1]+r[-1]@c.eye, p[1:]+np.einsum('ijk,ik->ij',r[1:],c.hinge())
def force(c,F):
    def error(q):
        h,u=positions(c,q)
        return q-(u[:,0]-h[0])*.001*F/c.K()
    z=root(error,np.zeros(c.n))
    if not z.success and np.max(abs(error(z.x)))>1.e-9:raise ValueError('no equilibrium')
    return z.x
def circle(c,q):
    p,r=pose(c,q)
    points=[]
    for i in range(c.n+1):
        a,b=c.segment(i)
        t=np.linspace(a,b,121)
        points.append(p[i]+(unit(t)*c.radius)@r[i].T)
    return np.vstack(points)
def fit(c,q):
    P=circle(c,q)
    def loss(x):return -np.sqrt(((P[:,0]-x)**2+P[:,1]**2).min())
    z=minimize_scalar(loss,bounds=(-4.,4.),method='bounded',options={'xatol':1.e-9})
    dist=np.linalg.norm(P-[z.x,0.],axis=1)
    return z.x,-z.fun,dist.max()
def expand(c,r):
    F=brentq(lambda F:fit(c,force(c,F))[1]-r,0.,220.)
    q=force(c,F);eye,hinges=positions(c,q)
    x,lo,hi=fit(c,q)
    stress=c.K()*q*1.e3*6./(c.t*c.width(c.nodes)**2)
    return dict(F=F,q=q,dx=x,lo=lo,hi=hi,eye=eye,eye_centered=eye-[x,0],MPa=stress,elastic_J=(q*q*c.K()).sum())
def inspect():
    for n in [5,8,12,18,36]:
        for small,p in [(1.39,1.),(1.39,.78),(1.53,1.),(1.39,.6),(1.31,.82),(1.78,1.16)]:
            c=Band(n=n,narrow=small,power=p);data=expand(c,10.08)
            print(n,small,p,*[round(data[k],3)for k in ('F','dx','hi')],data['eye_centered'].round(3),round(data['MPa'].max()),round(data['elastic_J'],3),flush=True)
    c=Band()
    for R in [9.50,10.01,10.05,10.10,10.25]:
        t=expand(c,R)
        print(R,t['F'],t['eye_centered'],t['q'].round(6),t['MPa'].round(0),flush=True)
if __name__=='__main__':inspect()
