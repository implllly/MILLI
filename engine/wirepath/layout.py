"""Bimanual branch dressing fixture. Frame x toward the AC-One left, y toward the base."""
from .strand import *
from opticalseat.reach import Frame,Arms,dual,TCP_AXES,Rz,Ry,product
from scipy.optimize import minimize
from functools import lru_cache
def mmv(a):return np.asarray(a)
@dataclass(frozen=True)
class Plate(Strand):
    X:float=379.
    Y:float=-6.
    Z:float=56.
    yaw:float=90.
    ltheta:float=32.
    rtheta:float=-35.
    lsign:int=-1
    rsign:int=1
    left:tuple=(9.,0.,23.)
    right:tuple=(-18.,0.,31.)
    origin:tuple=(-152.,-42.,10.)
    s1:float=160.
    row:float=42.
    gate1:float=-24.5
    spacing:float=32.
    hinge:float=.032
    drag:float=.000021
    throat:float=2.90
    broken:int=-1
    jam:int=-1
    ease:float=.205
    lip:float=.39
    rise:float=1.63
    clip_width:float=5.4
    clip_mu:float=.197
    cage_mu:float=.137
    tread:float=.70
    lead:float=16.
    boot_width:float=9.8
    deck_mu:float=.25
    clearance:float=.014
    shift:tuple=(0.,0.,0.)
    bridge:tuple=(0.,-1.,8.9)
    box:tuple=(86.,43.,17.8)
    parked:tuple=(25.,-52.,40.)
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
    @property
    def gates(self):
        return np.array([[self.gate1+self.spacing*i,self.row+self.shift[i],self.origin[2]]for i in range(3)])
    @property
    def boot(self):return np.array(self.origin)+[self.length+self.lead,0.,0.]
    @property
    def feeder(self):return np.array(self.origin)+[self.s1,0.,0.]
    @property
    def terminal(self):return np.r_[self.gate1+self.length+self.lead-self.s1,self.row,self.origin[2]]
    @property
    def home(self):
        return np.r_[self.boot+[0.,0.,22.],17.,self.feeder+[0.,0.,22.],10.]
    def check(self):
        super().check()
        assert self.lsign**2==self.rsign**2==1 and self.Z>29.
        assert self.broken in (-1,0,1,2)and self.jam in (-1,0,1,2)
        assert 2.1<self.throat<4.3 and self.hinge>0. and self.clip_width<8.
        assert self.origin[2]>7. and self.spacing>19.
def points(c,arm):
    if arm==0:
        return [c.boot+[0.,0.,22.],c.boot,c.boot+[0.,0.,32.],c.terminal+[0.,0.,32.],c.terminal,c.terminal+[8.,0.,5.]]
    return [c.feeder+[0.,0.,22.],c.feeder,c.feeder+[0.,0.,32.]]+[v+[0.,0.,z]for v in c.gates for z in (32.,-.5,24.)]+[np.array(c.parked)]
def margin(x,c,j):
    q=None;rows=[];s=x.servo[j]
    for v in points(c,j):
        q=x.one(Frame(c),j,np.r_[v,11.],q)
        rows.append(q[:6])
    return np.minimum(np.stack(rows)-s.low,s.high-np.stack(rows)).min()
def study():
    x=Arms();a=[]
    for X,yaw,Y in product((336.,361.,383.,402.,416.),(80.,90.,100.),(-19.,0.,17.)):
        both=[]
        for j in range(2):
            v=[]
            for theta,sgn in product((7.,17.,24.,32.,41.)if not j else(-14.,-26.,-35.,-46.,-51.),(1,-1)):
                t=Plate(X=X,Y=Y,yaw=yaw)
                t=replace(t,rtheta=theta,rsign=sgn)if j else replace(t,ltheta=theta,lsign=sgn)
                try:r=margin(x,t,j)
                except (ValueError,ArithmeticError):continue
                if r>.042:v.append((round(r,4),theta,sgn))
            if v:both.append(sorted(v,reverse=True))
        if len(both)==2:a.append((min(both[0][0][0],both[1][0][0]),X,yaw,Y,both))
    print('feasible',len(a))
    a.sort(reverse=True)
    for r,X,yaw,Y,b in a[:8]:print('pose',r,X,yaw,Y,b[0][:3],b[1][:3])
    (OUT/'poses.json').write_text(json.dumps(a))
def bend(c):
    # Pure design estimate for selecting fixture spacing, never imposed in simulation.
    s=c.s1;x=c.gate1-c.origin[0];y=c.row-c.origin[1];n=64;h=s/n
    assert math.hypot(x,y)<s
    def path(a):return np.stack([np.cos(a),np.sin(a)],-1).cumsum(0)*h
    def cost(a):return np.sum(1.-np.cos(np.diff(np.r_[0.,a,0.])))
    sol=minimize(cost,np.sin(np.pi*(np.arange(n)+.5)/n)*2.*y/s,method='SLSQP',
        constraints=[dict(type='eq',fun=lambda a:path(a)[-1]-[x,y])],tol=1.e-10)
    assert sol.success
    a=sol.x;v=np.diff(np.r_[0.,a,0.]);q=path(a)+np.array(c.origin[:2]);r=h/np.max(np.abs(v))
    print('static',x,y,round(r,3),q[::8].round(2).tolist())
if __name__=='__main__':
    for x in (-27.,-25.,-23.,-22.,-21.,-20.):
        bend(Plate(gate1=x))
    study()
