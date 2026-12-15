"""Two-dowel inspection nest, in millimetres. X follows the bore-spacing direction, Y points toward the base."""
from opticalseat.reach import Datum,Frame,Arms,dual,TCP_AXES,Rz,Ry,Rot,math,np,product,dataclass,replace,asdict
from pathlib import Path
import json
OUT=Path('experiments/datumplate')
STORE=OUT/'runs'
@dataclass(frozen=True)
class Nest(Datum):
    X:float=369.
    Y:float=8.
    Z:float=83.
    yaw:float=87.
    ltheta:float=33.
    rtheta:float=-31.
    lsign:int=-1
    rsign:int=1
    left:tuple=(13.,0.,29.)
    right:tuple=(-19.,0.,54.)
    tray:tuple=(85.,-6.,9.)
    stage:tuple=(-38.,5.,0.)
    park:tuple=(-128.,3.,45.)
    right_gap:float=16.
    pitch:float=64.
    spacing_error:float=.0
    normal_error:float=.0
    profile:str='diamond'
    clock:float=.0
    diameter:float=9.990
    flat:float=2.50
    relief:float=.55
    primary:float=18.
    secondary:float=10.
    lead:float=6.
    alpha:float=15.
    standoff:float=1.45
    bore:float=10.010
    edge:float=.31
    land:float=7.6
    thick:float=10.
    waist:float=23.0
    outer:float=32.
    lug:float=28.
    chamfer:float=4.
    rho:float=2700.
    stations:tuple=((-42.,-8.5),(-42.,8.5),(42.,0.))
    button:float=2.23
    pad_error:tuple=(0.,0.,0.)
    omitted:int=-1
    distributed:bool=True
    shoe:float=.82
    friction:float=.154
    stock_mu:float=.45
    button_mu:float=.263
    source:tuple=(.0,.0,.0)
    flip:bool=False
    density:int=144
    refine:int=6
    sides:int=192
    step:float=50.
    tau:float=220.
    ratio:float=16.
    iterations:int=65
    probe_radius:float=2.
    probe_mass:float=.0034
    probe_stiffness:float=335.
    probe_damping:float=1.65
    @property
    def dt(self):return self.step*1.e-6
    @property
    def center(self):return np.array(self.stage)
    @property
    def stock(self):return np.array(self.tray,dtype=float)
    @property
    def initial(self):return self.stock+[*self.source[:2],self.thick*.5+.003]
    @property
    def target(self):return self.center+[0.,0.,self.thick*.5]
    @property
    def centers(self):
        return np.array([[-self.pitch*.5,0.],[self.pitch*.5+self.spacing_error,self.normal_error]])
    @property
    def dowels(self):return np.array([[-self.pitch*.5,0.],[self.pitch*.5,0.]])
    @property
    def heights(self):return np.array([self.primary,self.secondary])-self.standoff
    @property
    def rub(self):return self.diameter*.5
    @property
    def delta(self):return (self.bore-self.diameter)*.5
    @property
    def touch(self):return self.center+np.column_stack((self.stations,np.full(3,self.thick)))
    @property
    def home(self):return np.r_[self.stock+[0.,0.,self.thick*.5+32.],32.,np.array(self.park),self.right_gap]
    def check(self):
        assert self.density-8*self.refine in (32,48,64,96,128,160,192,256,320,384,512,768) and self.refine in (0,4,6,8,12,16)
        assert self.sides>=64 and self.sides%4==0 and self.sides<=1536
        assert self.bore>9.94 and self.bore<10.56 and self.diameter>=9.91 and self.diameter<10.08 and self.bore+.01>self.diameter
        assert abs(self.spacing_error)<1. and abs(self.normal_error)<1. and self.land>self.bore/2.+self.edge
        assert self.profile in ('diamond','round','missing')and self.omitted in (-1,0,1,2)and 0.<self.flat<self.diameter*.45
        assert self.lsign**2==self.rsign**2==1 and self.Z>64. and self.lug==28. and self.pitch==64.
        assert self.step>=10. and self.step*2.1<=self.tau and abs(.001/self.dt-round(.001/self.dt))<1.e-6
        assert self.alpha<=25. and self.secondary>self.lead+self.standoff and max(map(abs,self.pad_error))<.6
def pts(c,j):
    if not j:
        yield c.home[:3];yield c.stock+[0.,0.,c.thick*.5]
        yield c.stock+[0.,0.,49.]
        yield c.target+[0.,0.,42.]
        yield c.target
        yield c.target+[0.,0.,44.]
        yield c.home[:3]
    else:
        yield c.home[4:7]
        for h in c.touch:
            yield h+[0.,0.,26.];yield h-[0.,0.,1.65];yield h+[0.,0.,26.]
        yield c.home[4:7]
def sweep():
    rows=[];a=Arms()
    for x,y,angle in product((346.,369.,391.),(-14.,8.,25.),(87.,94.,101.)):
        out=[]
        for j in range(2):
            table=[]
            for theta,sign in product(((20.,27.,33.,39.)if not j else(-17.,-23.,-31.,-39.)),(-1,1)):
                c=Nest(X=x,Y=y,yaw=angle)
                c=replace(c,rtheta=theta,rsign=sign)if j else replace(c,ltheta=theta,lsign=sign)
                try:value=float(a.route(Frame(c),j,pts(c,j)))
                except (ValueError,ArithmeticError):continue
                if value>.075:table.append([round(value,5),theta,sign])
            if table:out.append(sorted(table,reverse=True))
        if len(out)==2:rows.append([min(r[0][0]for r in out),x,y,angle,out])
    rows.sort(reverse=True)
    print('feasible',len(rows))
    for t,x,y,angle,r in rows[:10]:print(t,x,y,angle,r[0][:2],r[1][:2])
    (OUT/'reach.json').write_text(json.dumps(rows,indent=2))
if __name__=='__main__':sweep()
