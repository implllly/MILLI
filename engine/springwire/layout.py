"""AC-One reachability screen. Kinematics only, no success labels."""
from .section import *
from usbbay.bimanual import solve,dual
from precisionbench.servo import Servo,pack,TCP_AXES
from precisionbench import ProtocolSpec
from types import SimpleNamespace
from itertools import product
@dataclass(frozen=True)
class Design(Joint):
    end:tuple=(.08,-8.9)
    bite:float=.48
    spring:float=.044
    X:float=322.
    Y:float=4.
    Z:float=58.
    yaw:float=77.
    pick:tuple=(98.,-36.,-1.)
    ltheta:float=11.
    rtheta:float=-34.
    lsign:int=-1
    rsign:int=1
    slot:tuple=(6.,0.,12.)
    pen:tuple=(-64.,0.,44.)
    hold:float=22.15
    @property
    def R(self):return Rz(self.yaw)
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    @property
    def source(self):return np.array(self.pick)
    @property
    def press(self):return np.array([self.release_x,0.,0.])
    def world(self,p):return self.at+self.R@np.asarray(p)
    def orient(self,arm):
        b,k=(self.ltheta,self.lsign)if not arm else(self.rtheta,self.rsign)
        return self.R@Ry(b)@np.diag([-k,k,-1.])
    def startyaw(self,arm):
        side=self.rsign if arm else self.lsign
        t=self.yaw-180.*(side<0)
        return math.radians((t+180.)%360.-180.)
    def offset(self,arm):return np.array(self.pen) if arm else np.array(self.slot)+[0,0,self.hold]
class Arms:
    def __init__(self,m=dual):
        spec=ProtocolSpec(observation='proprio',cameras=(),command='joint',hz=100)
        self.m=m;self.d=mj.MjData(m)
        self.servo=[Servo(SimpleNamespace(m=m,d=self.d,a=8*i,tip=t+'_tcp'),spec)for i,t in enumerate(('left','right'))]
    def one(self,c,arm,u,prev=None):
        s=self.servo[arm];pt=c.world(u[:3]+c.offset(arm))
        if prev is None:
            angle=c.startyaw(arm)
            try:q=solve(pt,'R' if arm else'L',angle,u[3])[:6]
            except ValueError:
                q=solve([268.,-198. if arm else 198.,122.],'R' if arm else'L',angle,u[3])[:6]
        else:q=prev[:6]
        q=s.solve_fixture(pt*.001-s.base,c.orient(arm),q)
        if (q<s.low).any()or(q>s.high).any():raise ValueError('limits')
        return pack(q,u[3]*.001)
    def route(self,c,arm,targets):
        s=self.servo[arm];q=None;out=[]
        for p in targets:
            want=np.r_[p,9.]
            q=self.one(c,arm,want,q);out.append(q[:6])
        return np.minimum(out-s.low,s.high-out).min()
def points(c,i):
    if not i:
        return [c.source+[0,0,22],c.source,c.source+[0,0,32],(c.source+[0,0,62])*.5,np.array([0.,0.,30.]),np.array([0,0,-13.1])]
    return [c.press+[-42.,0.,26.],c.press+[0.,0.,26.],c.press,c.press+[0,0,-1.1]]
def scan():
    x=Arms();rows=[]
    for X,Y,yaw in product([300.,328.,355.,380.,405.],[-28.,0.,28.],[48.,62.,78.,90.,102.,118.,134.]):
        c=Design(X=X,Y=Y,yaw=yaw);choices=[[],[]]
        for i,(pitches,signs)in enumerate([([0,9,17,24],[-1,1]),([-20,-30,-39,-50],[1,-1])]):
            for a,k in product(pitches,signs):
                t=replace(c,ltheta=a,lsign=k)if not i else replace(c,rtheta=a,rsign=k)
                try:margin=x.route(t,i,points(t,i))
                except (ArithmeticError,ValueError):continue
                if margin>.035:choices[i].append((margin,a,k))
        if all(choices):
            rows.append([min(max(u)[0]for u in choices),X,Y,yaw,choices])
    rows.sort(reverse=True)
    print(len(rows),flush=True)
    (OUT/'poses.json').write_text(json.dumps(rows))
    for l,X,Y,yaw,a in rows[:6]:print(round(l,3),X,Y,yaw,[max(t)for t in a])
if __name__=='__main__':scan()
