"""Dual AC-One on the seal fixture. A passive press follows the right wrist.
The left arcuate pads move with the original finger slides and keep the centre clear.
"""
from .cradle import *
from springwire.layout import Arms,dual,TCP_AXES
from usbbay.station import robot,ROBOT as STOCK
from edgekey.form import Rz,Ry
from itertools import product
@dataclass(frozen=True)
class Cell(Track):
    X:float=431.
    Y:float=6.
    Z:float=85.
    yaw:float=90.
    ltheta:float=23.
    rtheta:float=-33.
    lsign:int=-1
    rsign:int=1
    socket:tuple=(5.5,0.,16.1)
    clevis:tuple=(-21.,0.,43.6)
    parked:tuple=(-103.,17.,23.)
    roof:float=29.1
    gap:float=62.
    @property
    def Rm(self):return Rz(self.yaw)
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    @property
    def home(self):return np.r_[self.pickup+[0.,0.,18.],46.,self.parked,self.gap]
    def world(self,q):return self.Rm@np.array(q)+self.at
    def local(self,v):return (np.asarray(v)*1.e3-self.at)@self.Rm
    def arm_shift(self,j):return np.array(self.clevis if j else self.socket)
    def orient(self,j):
        a,b=(self.rtheta,self.rsign)if j else(self.ltheta,self.lsign)
        return self.Rm@Ry(a)@np.diag([-b,b,-1.])
    def startyaw(self,j):
        s=self.rsign if j else self.lsign
        return math.radians(((self.yaw-180.*(s<0))+180.)%360.-180.)
    def guard(self):
        super().guard()
        assert self.lsign**2==self.rsign**2==1 and 42.<=self.gap<=78. and self.Z>56.
class ToolFrame:
    def __init__(self,c):self.c=c
    def __getattr__(self,n):return getattr(self.c,n)
    def offset(self,j):return self.c.arm_shift(j)
def reachable(c):
    x=Arms()
    rz=[c.parked,[0.,0.,c.roof],[0.,0.,11.2],[0.,0.,-1.8]]
    low=c.pickup+[0.,0.,-.21]
    lz=[low,c.home[:3],[*low[:2],c.roof],[0.,0.,c.roof],[0.,0.,c.start-.45]]
    return [round(x.route(ToolFrame(c),i,u),6)for i,u in enumerate((lz,rz))]
def quaternion(R):return np.roll(Rot.from_matrix(R).as_quat(),1)
def inertia(o,mass,where,extent):
    a,b,c=mm(extent)**2
    create(o,'inertial',pos=mm(where),mass=mass,diaginertia=np.array([b+c,a+c,a+b])*(mass/12.))
class Shop(Shoes):
    def __init__(self,c):
        super().__init__(c,robot())
        # The URDF has an unscaled visual group and a separate convex collision group.
        for g in self.w.findall('.//geom'):
            if g.get('contype')!=str(STOCK):continue
            left='left'in((g.get('name')or'')+(g.get('mesh')or''))
            g.set('contype',str(LEFT if left else RIGHT))
            g.set('conaffinity',str(HUB|RUB|FEED|FRAME|TABLE|(PETAL|PRESS|MOUNT|RIGHT if left else JAW|LEFT|PETAL|PRESS)))
        self.left();self.right();self.fixture()
    def left(self):
        c=self.c;L=c.Rm.T@c.orient(0)@TCP_AXES.T
        for j,k in enumerate(('left_link7','left_link8')):
            sign=c.lsign*(1-2*j)
            pos=(dual.site('left_tcp').pos-dual.body(k).pos)*1.e3-L.T@c.arm_shift(0)
            parent=self.w.find(".//body[@name='%s']"%k)
            s=create(parent,'body',name='shoe'+str(j),gravcomp=1.,pos=mm(pos),quat=quaternion(L.T))
            inertia(s,.01661,[.62,-5.81*sign,2.44],[26.,11.,12.6])
            self.pad(s,j,sign,RIGHT|MOUNT|PETAL|PRESS|(PADM if j==0 else PADP))
            create(s,'site',name='shoe'+str(j),size=.00017)
            z=c.arm_shift(0);label='web'+str(j)
            h=z+Ry(c.ltheta)[:,2]*7.0
            points=[(x,y*sign,v)for x,v in ((-4.76,6.08),(4.76,6.08),(h[0]+5.7,h[2]),(h[0]-5.7,h[2]))for y in (.02,2.524)]
            create(self.assets,'mesh',name=label,vertex=mm(points).ravel(),inertia='convex')
            self.geom(s,label,'mesh',LEFT,HUB|RUB|FEED|FRAME|TABLE|PETAL|PRESS|MOUNT|RIGHT,.25,mesh=label)
    def right(self):
        c=self.c;L=c.Rm.T@c.orient(1)@TCP_AXES.T
        offset=dual.site('right_tcp').pos*1.e3-L.T@c.arm_shift(1)
        parent=self.w.find(".//body[@name='right_link16']")
        p=create(parent,'body',name='sleeve',gravcomp=1.,pos=mm(offset),quat=quaternion(L.T))
        inertia(p,.1034,[-11.24,0.,26.84],[48.,43.,45.9])
        self.fingers(p)
        # Post and short link on the rear quadrant. The optical axis through the bore is unobstructed by the post.
        a=np.array([-20.31,0.,22.18]);t=c.arm_shift(1);axis=Ry(c.rtheta)[:,2]
        for i,(u,v,r)in enumerate(((a,t,5.12),(t,t+axis*61.,5.72))):
            self.geom(p,'mount_stub'+str(i),'capsule',MOUNT,HUB|RUB|FEED|JAW|FRAME|TABLE|LEFT,.217,fromto=mm([*u,*v]),size=r*.001)
        for f in p.findall("./body"):
            # Cancel only gravity. Every leaf still has inertia, spring, stop and contact dynamics.
            f.set('gravcomp','1')
    def fixture(self):
        c=self.c
        def box(o,name,pt,dims,k=FRAME):
            return self.geom(o,name,'box',k,RUB|ARM|JAW|MOUNT|PETAL|PRESS,.334,pos=mm(pt),size=mm(dims)*.5)
        def disk(o,name,r,lo,hi,k=FRAME):
            return self.cylinder(o,name,k,r,lo,hi,.265)
        box(self.w,'bench',[410.,0.,-13.],[984.,1286.,26.],TABLE)
        box(self.w,'sheet',[407.,0.,1.1],[616.,862.,2.2],TABLE)
        a=create(self.w,'body',name='piston',pos=mm(c.at),quat=quaternion(c.Rm))
        self.piston(a);h=2.2-c.Z
        box(a,'bridge',[47.,0.,h+7.5],[230.,116.,15.])
        disk(a,'holder',38.,h+15.,h+25.)
        disk(a,'housing',28.64,h+25.,-24.86)
        disk(a,'chuck',21.43,-24.86,-16.12)
        disk(a,'base',14.52,-16.12,-14.12)
        rack=create(a,'body',name='nest',pos=mm(c.pickup))
        self.nest(rack)
        disk(rack,'pedestal',23.62,h+15.-c.feed_h,-c.r0-18.08)
        box(a,'stop_rail',[54.,-46.7,h+19.9],[184.,9.67,9.8])
        self.ring(c.world(c.pickup+[0.,0.,.0005]))
class Machine(Arms):
    def __init__(self,c):
        self.c=c;self.frame=ToolFrame(c);die=Shop(c)
        self.xml=ET.tostring(die.root,encoding='unicode')
        m=mj.MjModel.from_xml_string(self.xml)
        super().__init__(m)
        self.meter=Meter(self,c.at)
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        assert m.nu==16 and m.neq==0 and m.ntendon==0
        assert self.meter.q==24 and self.meter.v==24 and self.meter.index[5]==16
        self.reset()
    def reset(self):
        c=self.c;d=self.d;m=self.m
        mj.mj_resetData(m,d)
        q=self.desired(c.home)
        d.qpos[:16]=q;d.ctrl[:]=q
        self.meter.prepare(d)
        if d.ncon:raise ValueError(('initial contact',[(self.names[i],self.names[j],round(-h*1.e3,3))for (i,j),h in zip(d.contact.geom[:5],d.contact.dist[:5])]))
        np.testing.assert_allclose(c.local(d.site('face').xpos),c.home[4:7],rtol=0.,atol=2.e-5)
        for k in ('face','shoe0','shoe1'):np.testing.assert_allclose(d.site(k).xmat.reshape(3,3),c.Rm,rtol=0.,atol=1.e-7)
        for i in range(2):
            np.testing.assert_allclose(c.local(d.site('shoe'+str(i)).xpos),c.home[:3]+[0.,c.lsign*(1-2*i)*c.home[3]*.5,0.],atol=2.e-5)
    def desired(self,u,q=None):
        return np.r_[self.one(self.frame,0,u[:4],None if q is None else q[:8]),self.one(self.frame,1,u[4:8],None if q is None else q[8:16])]
def survey(c):
    print('limits',reachable(c),flush=True)
    u=Machine(c);m=u.m;d=u.d
    print('model',m.nbody,m.nq,m.nv,m.ngeom,m.nmeshface,m.nu,m.neq,m.ntendon,'sites',u.meter.index,'mass',c.mass)
    for i,tar in enumerate(([0.,0.,c.roof],[0.,0.,c.start],[0.,0.,0.])):
        r=c.home;r[4:7]=tar;d.qpos[:16]=u.desired(r);u.meter.prepare(d)
        print(i,d.ncon,[(u.names[a],u.names[b],round(z*1000,4))for (a,b),z in zip(d.contact.geom[:4],d.contact.dist[:4])])
if __name__=='__main__':survey(Cell(**(json.loads(sys.argv[1])if len(sys.argv)>1 else{})))
