"""Dual-arm thin-slide workcell. Local x points left in the AC-One's head image; y toward the robot. Millimetres."""
from opticalseat.reach import Datum,Frame,Arms,dual,TCP_AXES,Rz,Ry,Rot,math,np,product,dataclass,replace,asdict
from pathlib import Path
import json
OUT=Path('experiments/microstage');STORE=OUT/'runs'
@dataclass(frozen=True)
class Deck(Datum):
    X:float=371.
    Y:float=16.
    Z:float=79.
    yaw:float=98.
    ltheta:float=28.
    rtheta:float=-30.
    lsign:int=-1
    rsign:int=1
    left:tuple=(12.,0.,26.)
    right:tuple=(-10.,0.,26.)
    stage:tuple=(-28.,2.,0.)
    roof:float=41.
    tray:tuple=(104.,-7.,12.)
    pitch:float=40.
    grip:float=26.25
    length:float=76.
    width:float=26.
    thick:float=1.
    notch:float=.028
    density:float=2500.
    tray_clear:float=.29
    upper:float=.49
    overlap:float=5.2
    pivot:tuple=(-52.,13.25)
    spring:float=.038
    loss:float=.00054
    offset:float=.093
    well:float=8.
    nose:float=2.45
    heel:float=3.7
    slide_rad:float=45.5
    handle_rad:float=26.
    stylus:float=2.
    handle_z:float=4.9
    handle_h:float=9.
    step:float=50.
    press:float=6.2
    tray_mu:float=.273
    shoe_mu:float=.682
    guide_mu:float=.17
    glass_mu:float=.209
    support_mu:float=.265
    jam:bool=False
    missing:bool=False
    twin:int=-1
    flip:int=-1
    initial:tuple=(0.,0.,0.)
    serials:tuple=(4,5,6)
    target_slot:int=1
    right_gap:float=14.
    fixed_guard:float=1.60
    sidewall:float=1.65
    shoe:float=.77
    inset:float=.21
    pad_length:float=13.6
    cradle:bool=False
    tunnel:float=1.098
    depth:float=.425
    ratio:float=3.
    tau:float=225.
    @property
    def dt(self):return self.step*1.e-6
    @property
    def mass(self):return self.length*self.width*self.thick*self.density*1.e-9
    @property
    def center(self):return np.asarray(self.stage)
    def rack(self,j):
        return np.asarray(self.tray)+[0.,self.pitch*(j-1),0.]
    @property
    def target(self):return self.center+[0.,0.,self.thick*.5]
    def initial_slide(self,j):
        return self.rack(j)+[0.,0.,self.thick*.5+self.notch]
    def grasp(self,j):return self.initial_slide(j)+[self.grip,0.,0.]
    def lever(self,a):
        return self.center+np.r_[self.pivot,self.handle_z]+[-self.handle_rad*math.cos(a),-self.handle_rad*math.sin(a),0.]
    def presspoint(self,a=0.):
        return self.lever(a)+[0.,self.stylus+self.heel,0.]
    @property
    def socket(self):return self.center+[self.grip,0.,self.thick*.5]
    @property
    def home(self):return np.r_[self.grasp(1)+[0.,0.,26.],31.4,self.presspoint()+[-7.,6.,32.],self.right_gap]
    def check(self):
        assert self.length>74. and 25.6<=self.width<=26.2 and .87<=self.thick<=1.19
        assert 1.e-5<=self.dt<=.5*self.tau*1.e-6 and abs(.001/self.dt-round(.001/self.dt))<1.e-6
        assert self.lsign**2==self.rsign**2==1 and self.pitch>=37. and self.Z>41.
        assert 0<=self.spring<.34 and 0.<self.upper<=2.
        assert sorted(self.serials)==[4,5,6]and self.target_slot in range(3)
        assert self.twin in (-1,0,1,2)and self.flip in (-1,0,1,2)
def pts(c,j):
    if not j:
        for i in range(3):
            a=c.grasp(i)
            yield a+[0.,0.,26.]
            yield a
            yield a+[9.,0.,0.]
            yield a+[9.,0.,29.]
            yield c.socket+[0.,3.,38.]
            yield c.socket+[0.,3.,.38]
            yield c.socket
            yield c.socket+[0.,0.,33.]
    else:
        for v in [c.presspoint()+[-7.,6.,32.],c.presspoint()+[0.,3.,0.],c.presspoint(.21),c.presspoint(),c.presspoint()+[0.,0.,29.]]:
            yield v
def margin(a,c,j):
    s=a.servo[j];q=None;v=[]
    for p in pts(c,j):
        q=a.one(Frame(c),j,np.r_[p,27. if not j else 14.],q)
        v.append(q[:6])
    return float(np.minimum(np.stack(v)-s.low,s.high-np.stack(v)).min())
def sweep():
    out=[];a=Arms()
    for X,Y,yaw in product((347.,371.,391.,410.,430.),(-16.,1.,16.),(82.,90.,98.)):
        study=[]
        for j in range(2):
            valid=[]
            for theta,sign in product((9.,19.,28.,36.,44.)if not j else(-12.,-22.,-30.,-38.,-44.),(-1,1)):
                c=Deck(X=X,Y=Y,yaw=yaw)
                c=replace(c,rtheta=theta,rsign=sign)if j else replace(c,ltheta=theta,lsign=sign)
                try:t=margin(a,c,j)
                except (ValueError,ArithmeticError):continue
                if t>.047:valid.append((round(t,5),theta,sign))
            if valid:study.append(sorted(valid,reverse=True))
        if len(study)==2:out.append((min(x[0][0]for x in study),X,Y,yaw,study))
    out.sort(reverse=True)
    print('feasible',len(out))
    for t,X,Y,yaw,r in out[:12]:print(t,X,Y,yaw,r[0][:3],r[1][:3])
    (OUT/'kinematic.json').write_text(json.dumps(out,indent=1))
if __name__=='__main__':sweep()
