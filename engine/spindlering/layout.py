"""Spindle service bench, mm. The spindle axis is vertical; local +X faces the AC-One left arm."""
from .mechanism import *
from edgekey.form import Rz,Ry
from springwire.layout import Arms,dual,TCP_AXES
from itertools import product
@dataclass(frozen=True)
class Cell(Gear):
    # Time constant and implicit bending damping screened against a ten and five microsecond reference.
    step:float=10.
    tau:float=76.
    share:float=3.1e-9
    damp:float=134.
    X:float=398.
    Y:float=4.
    Z:float=71.
    yaw:float=90.
    ltheta:float=16.
    rtheta:float=-32.
    lsign:int=-1
    rsign:int=1
    cradle:tuple=(103.,31.,-4.)
    shelf:tuple=(-96.,29.,-3.)
    slot:tuple=(5.2,0.,18.)
    bracket:tuple=(-24.,0.,33.)
    radius_b:float=10.
    outside:float=21.
    width_b:float=12.
    relief:float=.624
    mass:float=.069
    gap:float=24.4
    padAngle:float=17.
    rubber:float=.714
    pad_tau:float=330.
    round_supports:bool=True
    multi:bool=True
    enclosure:bool=True
    drop:float=.000021
    foam:float=.885
    @property
    def base(self):return np.array([self.X,self.Y,self.Z])
    @property
    def at(self):return self.base
    @property
    def R(self):return Rz(self.yaw)
    def world(self,p):return self.at+self.R@np.asarray(p)
    def orient(self,arm):
        b,k=(self.ltheta,self.lsign)if not arm else(self.rtheta,self.rsign)
        return self.R@Ry(b)@np.diag([-k,k,-1.])
    def startyaw(self,arm):
        side=self.rsign if arm else self.lsign
        return math.radians(((self.yaw-180.*(side<0))+180.)%360.-180.)
    def offset(self,arm):return np.array(self.bracket if arm else self.slot)
    @property
    def pickup(self):return np.array(self.cradle)
    @property
    def ring_source(self):return np.array(self.shelf)
    @property
    def tip_source(self):return self.ring_source+[self.eye[0],0.,0.]
    @property
    def hub(self):return np.r_[0.,0.,self.lower+.5*self.width_b]
    @property
    def home(self):return np.r_[self.pickup+[0.,0.,31.],63.,self.tip_source+[0.,0.,29.],2.*self.q0]
    def validate(self):
        super().validate()
        assert .000001<=self.drop<=.020 and .18<=self.foam<=.97
        assert self.Z>=48. and self.lsign**2==self.rsign**2==1
        assert self.radius_b>=9.99 and self.outside>20.8 and self.width_b>=11.88
        assert 22.6<self.gap<27.8 and 13.<self.padAngle<23.
def limits(c,x):
    a0=c.pickup;a1=c.hub
    b0=c.tip_source;b1=np.array([-10.87,0.,0.])
    rows=[]
    for j,(src,dst,dz) in enumerate(((a0,a1,33.),(b0,b1,31.))):
        targets=[src+[0.,0.,dz],src,src+[0.,0.,dz],(src+dst)/2.+[0.,0.,dz],dst+[0.,0.,dz],dst,dst+[0.,0.,dz]]
        try:margin=x.route(c,j,targets)
        except (ValueError,ArithmeticError):margin=-1.
        rows.append(round(margin,4))
    return min(rows),rows
def scan():
    x=Arms();good=[]
    for X,Y,yaw in product((366.,386.,404.,420.,438.),(-14.,4.,21.),(79.,85.,90.,96.,101.)):
        c=Cell(X=X,Y=Y,yaw=yaw)
        opts=[[],[]]
        for j,angles in enumerate(((0.,10.,16.,21.,28.),(-14.,-22.,-29.,-34.,-39.,-47.))):
            for t in angles:
                probe=replace(c,ltheta=t)if not j else replace(c,rtheta=t)
                a,b=limits(probe,x)
                if b[j]>.071:opts[j].append((b[j],t))
        if all(opts):
            good.append((min(max(side)[0]for side in opts),X,Y,yaw,opts))
    good.sort(reverse=True)
    print('basic',limits(Cell(),x),len(good))
    for k in good[:5]:print(k)
    for X in (366.,386.,404.,420.,438.):
        rows=[item for item in good if item[1]==X]
        if rows:print(X,max(rows))
    (OUT/'reach.json').write_text(json.dumps(good))
if __name__=='__main__':scan()
