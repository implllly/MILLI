"""Transfer a machined bridge onto a round and a relieved dowel and inspect its top lands.
Robot actuation is the sole applied control. A separate passive plunger measures real probe deflection.
"""
from .shape import *
from pistongland.model import mm,create,attr
from pistongland.arm import inertia,quaternion
from usbbay.station import robot,ROBOT as STOCK
from metrology import acone as ac
from xml.etree import ElementTree as ET
from time import perf_counter
import sys
import mujoco as mj
PART,WALL1,WALL2,PRIMARY,SECONDARY,FOOT,CLAMP,BASE,TRAY,EDGE,SHOE0,SHOE1,PROBE,BALL,LEFT,RIGHT=[1<<k for k in range(16)]
BORES=WALL1|WALL2;CUT=PART|BORES
PINS=PRIMARY|SECONDARY;LEG=PINS|FOOT|CLAMP|BASE;SOURCE=TRAY|EDGE
FIX=LEG|SOURCE;GRIP=SHOE0|SHOE1;TOOL=PROBE|BALL
ARM=LEFT|RIGHT;MOVING=ARM|CUT|GRIP|TOOL
class Scene:
    def __init__(self,c,arm=True):
        self.c=c;c.check()
        root=self.root=robot()if arm else ET.fromstring("""<mujoco><compiler angle="radian" inertiafromgeom="false"/><asset/><option/><worldbody/></mujoco>""")
        opt=root.find('option')
        opt.attrib.update(timestep=attr(c.dt),integrator='implicitfast',cone='elliptic',solver='Newton',
            iterations=attr(c.iterations),tolerance='1e-11',gravity=attr([0.,0.,-9.81]),jacobian='sparse',impratio=attr(c.ratio),
            ccd_iterations='128',ccd_tolerance='1e-11')
        flags=opt.find('flag')
        if flags is None:flags=create(opt,'flag')
        flags.set('multiccd','disable')
        self.world=root.find('worldbody');self.assets=root.find('asset')
        if arm:
            for g in self.world.findall('.//geom'):
                if g.get('contype')!=str(STOCK):continue
                left='left'in((g.get('name')or'')+(g.get('mesh')or''))
                g.set('contype',str(LEFT if left else RIGHT))
                g.set('conaffinity',str(FIX|CUT|(RIGHT|TOOL if left else LEFT|GRIP)))
            self.hands()
        self.fixture=self.frame(self.world,'inspection',c.at,c.Rm)
        self.nest=self.frame(self.fixture,'nest',c.center)
        self.feed=self.frame(self.fixture,'feeder',c.stock)
        self.base()
        self.part()
        self.xml=ET.tostring(root,encoding='unicode')
        self.m=m=mj.MjModel.from_xml_string(self.xml)
        if arm:
            ac.validate(m)
            assert m.ncam==3 and m.nu==16 and m.nq==24 and m.nv==23 and m.joint('plunger').id==16
        assert not m.nmocap and not m.neq and not m.ntendon
        assert not m.body_gravcomp[m.body('bridge_plate').id]
        assert abs(m.body('bridge_plate').mass[0]-self.physical[0])<1.e-10
    def frame(self,p,k,at,R=None,**kw):
        if R is not None:kw['quat']=quaternion(R)
        return create(p,'body',name=k,pos=mm(at),**kw)
    def geometry(self,p,k,typ,cat,mask,mu=.194,**kw):
        c=self.c
        priority=6 if cat&BALL else 5 if cat&PINS else 4 if cat&GRIP else 3 if cat&(FIX|TOOL)else 2
        return create(p,'geom',name=k,type=typ,contype=cat,conaffinity=mask,priority=priority,condim=3,
            friction=[mu,.0001,.00001],solref=[c.tau*1.e-6,1.],solimp=[.83,.975,.000024,.5,2.],**kw)
    def box(self,p,k,at,dims,*a):
        return self.geometry(p,k,'box',*a,pos=mm(at),size=mm(dims)*.5)
    def circle(self,p,k,r,start,end,*a):
        return self.geometry(p,k,'cylinder',*a,fromto=mm([*start,*end]),size=r*.001)
    def store(self,k,pts):
        create(self.assets,'mesh',name=k,vertex=mm(pts).ravel(),inertia='convex')
    def hull(self,p,k,v,*a):
        self.store(k,v)
        return self.geometry(p,k,'mesh',*a,mesh=k)
    def hands(self):
        c=self.c
        for j,links in enumerate((('left_link7','left_link8'),('right_link17','right_link18'))):
            s='right'if j else'left'
            L=c.Rm.T@c.orient(j)@TCP_AXES.T
            for i,key in enumerate(links):
                sign=(c.rsign if j else c.lsign)*(1-2*i)
                addr=(dual.site(s+'_tcp').pos-dual.body(key).pos)*1.e3-L.T@c.arm_shift(j)
                parent=self.world.find(".//body[@name='%s']"%key)
                k=('point'if j else'shoe')+str(i)
                f=self.frame(parent,k,addr,L.T,gravcomp=1.)
                create(f,'site',name=k,size=.0001)
                tp=c.arm_shift(j);ahead=Ry(c.rtheta if j else c.ltheta)[:,2]
                inertia(f,.0195 if j else .0142,tp*.62+ahead*1.4,[17.,5.,31.])
                if j:
                    args=PROBE,CUT|FIX|LEFT|GRIP,.185
                    t=tp+ahead*2.75
                    if i==0:
                        self.box(f,'brace',[t[0],1.45*sign,t[2]],[8.,3.2,5.3],*args)
                        continue
                    y=-sign*c.right_gap*.5
                    self.circle(f,'gauge_stock',5.35,[0.,y,23.5],[0.,y,43.1],*args)
                    self.circle(f,'gauge_sleeve',3.61,[0.,y,20.16],[0.,y,25.9],*args)
                    u=[[x,y+dy,z]for x,dy,z in product((-3.5,2.),(-3.35,3.35),(35.4,41.6))]
                    u.extend([t[0]+x,dy,t[2]+z]for x,dy,z in product((-4.,4.),(-2.6,1.34),(-3.,3.)))
                    self.hull(f,'gauge_claw',u,*args)
                    # Independent unactuated stroke along the tool axis; ball apex is q = 0.
                    q=self.frame(f,'stylus',[0.,y,0.])
                    create(q,'joint',name='plunger',type='slide',axis=[0.,0.,1.],limited='true',range=mm([-.32,3.65]),
                        damping=c.probe_damping,stiffness=c.probe_stiffness,solreflimit=[.00035,1.],solimplimit=[.9,.99,.00005])
                    inertia(q,c.probe_mass,[0.,0.,12.],[3.3,3.3,22.])
                    self.circle(q,'pin_stem',.78,[0.,0.,2.],[0.,0.,22.85],*args)
                    self.circle(q,'pin_ring',1.85,[0.,0.,14.3],[0.,0.,19.8],*args)
                    self.geometry(q,'ruby','sphere',BALL,CUT|FIX|LEFT|GRIP,.119,pos=mm([0.,0.,c.probe_radius]),size=.001*c.probe_radius)
                    create(q,'site',name='apex',size=.0001)
                    continue
                cat=SHOE0<<i
                mask=FIX|CUT|TOOL|RIGHT|(SHOE1>>i)
                args=cat,mask,c.shoe
                if not c.distributed:
                    self.box(f,k+'face',[0.,sign*.155,0.],[20.4,.94,7.54],*args)
                if c.distributed:self.box(f,k+'core',[0.,sign*.258,0.],[20.4,.728,7.54],*args)
                for jx,jz in product((0,1),repeat=2)if c.distributed else ():
                    self.box(f,k+'land'+str(jx)+str(jz)+'face',[(2*jx-1)*7.38,sign*.034,(2*jz-1)*2.31],[5.34,.698,2.19],*args)
                self.box(f,k+'back',[0.,sign*1.85,1.74],[23.9,2.61,11.86],*args)
                pts=[[x,dy*sign,z]for x,dy,z in product((-10.9,10.9),(.61,3.2),(4.75,6.92))]
                end=tp+ahead*6.5
                pts.extend([end[0]+x,dy*sign,end[2]+z]for x,dy,z in product((-4.,4.),(.0,3.1),(-3.,3.)))
                self.hull(f,k+'stem',pts,*args)
    def base(self):
        c=self.c;p=self.nest;q=self.feed;v=c.standoff
        self.box(p,'surface',[0.,0.,-v-12.],[119.,85.,24.],BASE,MOVING,.25)
        self.box(q,'carrier',[0.,0.,-16.5],[111.,71.,25.],BASE,MOVING,.28)
        self.box(self.fixture,'machine_table',[15.,0.,-38.7],[370.,248.,22.],BASE,MOVING,.24)
        self.box(p,'clamp_block',[0.,-35.,4.6],[57.,10.7,12.1],CLAMP,MOVING,.236)
        for i,s in enumerate((-1.,1.)):
            self.circle(p,'fixture_bolt'+str(i),3.,[s*49.,31.,-v],[s*49.,31.,3.7],CLAMP,MOVING,.23)
            for j,t in enumerate((-1.,1.)):
                self.circle(q,'tray_stop'+str(i)+str(j),1.85,[s*42.,t*8.,-4.],[s*42.,t*8.,0.],TRAY,MOVING,.33)
                self.box(q,'nest_ear'+str(i)+str(j),[s*32.,t*19.15,1.18],[16.2,5.3,10.32],EDGE,MOVING,.248)
            self.box(q,'nest_end'+str(i),[s*49.5,0.,.64],[6.15,17.85,9.28],EDGE,MOVING,.28)
        for j,xy in enumerate(c.stations):
            if j==c.omitted:continue
            self.circle(p,'rest'+str(j),c.button,[*xy,-v],[*xy,c.pad_error[j]],FOOT,MOVING,c.button_mu)
        for j,xy in enumerate(c.dowels):
            pts=heads(c,j)
            if pts is not None:
                self.hull(p,'locator'+str(j),pts+[*xy,0.],(PRIMARY if j==0 else SECONDARY),MOVING,c.friction)
    def part(self):
        c=self.c;l=c.thick*.5
        p=self.frame(self.world,'bridge_plate',c.world(c.initial),c.Rm@Rz(c.source[2])@Ry(180.*int(c.flip)))
        create(p,'freejoint',name='workpiece')
        self.physical=mass,com,J=inertia_plate(c)
        create(p,'inertial',mass=mass,pos=mm(com),fullinertia=[J[0,0],J[1,1],J[2,2],J[0,1],J[0,2],J[1,2]])
        mask=FIX|ARM|TOOL|GRIP
        for k,v in outer_blocks(c):
            self.hull(p,k,prism(v,-l,l),PART,mask,c.stock_mu)
        for j,v in wall_sectors(c):
            label='bush'+str(j);self.store(label,v)
            for i,xy in enumerate(c.centers):
                for n in range(4):
                    index=j+n*(c.density//4)
                    self.geometry(p,'bore'+str(i)+'_'+str(index),'mesh',WALL1<<i,mask,c.stock_mu,
                        mesh=label,quat=quaternion(Rz(n*90.)),pos=mm([*xy,0.]))
class Rig(Arms):
    def __init__(self,c):
        self.c=c;u=Scene(c);self.xml=u.xml
        super().__init__(u.m)
        self.names=[self.m.geom(i).name for i in range(self.m.ngeom)]
        self.mass=u.physical[0];self.reset()
    def desired(self,w,q=None,yaw=0.):
        return np.r_[self.one(Frame(self.c,yaw),0,w[:4],None if q is None else q[:8]),
                      self.one(Frame(self.c),1,w[4:8],None if q is None else q[8:])]
    def hits(self):
        return [(self.names[i],self.names[j],round(-z*1.e6,6))for (i,j),z in zip(self.d.contact.geom,self.d.contact.dist)]
    def reset(self):
        c=self.c;m=self.m;d=self.d
        mj.mj_resetData(m,d)
        d.ctrl[:]=d.qpos[:16]=self.desired(c.home)
        mj.mj_forward(m,d)
        if d.ncon:raise ValueError(('initial contact',self.hits()[:12]))
        for j,s in enumerate((c.lsign,c.rsign)):
            for i in range(2):
                t=d.site(('point'if j else'shoe')+str(i))
                expect=c.home[j*4:j*4+3]+np.array([0.,s*(1-2*i)*c.home[j*4+3]*.5,0.])
                np.testing.assert_allclose(c.local(t.xpos),expect,rtol=0.,atol=5.e-6)
                np.testing.assert_allclose(t.xmat.reshape(3,3),c.Rm,rtol=0.,atol=1.e-7)
        np.testing.assert_allclose(c.local(d.site('apex').xpos),c.home[4:7],atol=5.e-6,rtol=0.)
