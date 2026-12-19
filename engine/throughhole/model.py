"""Physical 2 by 3 programming header, target from Arduino UNO Rev3e. All geometry in millimetres.
The part and all six pins are one free rigid body. A pre-bent lead is a manufactured fault.
There is no contact-triggered event that changes pose or inserts an invisible constraint.
"""
from .eagle import ROOT,rot,np,json,pi,hashlib,DIGEST
from usbbay.station import robot,solve,parked,ROBOT,mj,Rot
from ethernet.mechanics import node,body,mm,xml,Structure
from dataclasses import dataclass,asdict,replace
from functools import lru_cache
from types import SimpleNamespace
from pathlib import Path
BOARD=128;BUSH=1;PIN=2;HOUSE=4;POST=16;TOOL=32;LEDGE=64
PART=PIN|HOUSE|POST
ALL=PART|TOOL
THICK=1.60;PITCH=2.54;H=2.54;TAIL=2.54;WIDTH=.635;TOP=8.382;LAND=.035;TIP=.38;REACH=13.
OUT=ROOT/'dynamic'
DOC=json.loads((ROOT/'board.json').read_text());assert DOC['sha256']==DIGEST
PADS=np.array(DOC['offsets']);ORIGIN=np.array(DOC['center'])
DATA={v['name']:v for v in DOC['elements']}
def R3(angle):return Rot.from_euler('z',angle,degrees=True).as_matrix()
def square(x):return np.array([[-x,-x],[x,-x],[x,x],[-x,x]])
def vector(z):return np.array([0.,0.,z])
@dataclass(frozen=True)
class Config:
    X:float=396.
    Y:float=-18.
    Z:float=33.
    angle:float=-90.
    feed_x:float=-102.
    feed_y:float=-95.
    feed_z:float=0.
    hand:str='L'
    flip:bool=False
    sides:int=64
    step:float=50.
    diameter:float=.95
    width:float=WIDTH
    bend:int=0
    bend_mm:float=.20
    miss:int=0
    pitch:float=2.54
    ratio:float=25.
    pad_tau:float=.00070
    pad_imp:float=.925
    pad_mu:float=.72
    metal_tau:float=.00018
    head_yaw:float=0.
    source_x:float=0.
    source_y:float=0.
    def check(self):
        if self.sides%8 or not 16<=self.sides<=160:raise ValueError('bore polygons')
        if self.step not in (100.,50.,25.,12.5):raise ValueError('step')
        if not 0<self.diameter<1.4 or not .35<self.width<.86:raise ValueError('size')
        if self.hand not in ('L','R') or not 0<=self.bend<=6 or not 0<=self.miss<=6:raise ValueError('fault')
    @property
    def at(self):return np.r_[self.X,self.Y,self.Z]
    @property
    def R(self):return R3(self.angle)
    @property
    def src(self):return np.array([self.feed_x,self.feed_y,self.feed_z],float)
    def world(self,x):return self.at+self.R@x
    def joints(self,u,gap,theta=0.):
        a=np.deg2rad(self.angle+theta)+(np.pi if self.flip else 0.)
        return solve(self.world(np.array(u)+vector(REACH+H/2)),self.hand,a,gap)
def occupied():
    """Occupied exterior volumes, distinct packages at their EAGLE coordinates. A few small passive envelope heights are estimates."""
    for e in DOC['elements']:
        ref=e['ref'];n=e['name']
        if not e['top']or n in ('ICSP','JP2','GROUND','RESET-EN','FD1','FD2','FD3'):continue
        xy=np.array(e['xy'])-ORIGIN;a=e['angle']
        dim={'DIL28-3':(35.6,10.1,8.6),'PANASONIC_D':(6.6,6.6,5.65),'SOT223':(6.7,7.3,1.65),
            '2X03':(7.62,5.08,TOP),'MINIMELF':(3.6,1.65,1.68),'TS42':(6.3,6.5,3.4),'MLF32':(5.,5.,.92),
            '0805':(2.03,1.26,.95),'SOT23-DBV':(3.0,2.87,1.55),'MSOP08':(3.,4.9,1.1),
            'CAY16':(3.2,1.62,.55),'QS':(3.2,2.5,.9),'SMB':(5.4,3.6,2.2),'L1812':(4.6,3.2,1.),
            'RESONATOR':(3.23,1.3,.85),'SOT-23':(3.05,2.8,1.12),'CHIP-LED0805':(2.,1.3,1.)}.get(ref,(1.62,.85,.81))
        if ref.startswith('1X'):dim=(int(ref[2:])*2.54,2.54,8.5)
        if n=='X1':dim=(14.2,9.1,11.);a=0.;xy+=[-.52,-.05]
        if n=='X2':dim=(16.5,12.1,11.03);a=0.;xy+=[-.66,0.]
        yield n,xy,a,np.array(dim)
def mountings(doc,side,c):
    """Narrow replaceable tips bolted to the standard AC-One fingers. Each attachment has mass and inertia."""
    # direction = +Y for finger 1 in the wrist approach frame.
    names=('left_link7','left_link8')if side=='L'else('right_link17','right_link18')
    for i,key in enumerate(names):
        b=doc.find(".//body[@name='%s']"%key)
        h=1 if i==0 else -1
        # Finger frame X points down and Z points forward. Reconstructed from dual.xml at zero opening.
        parent=node(b,'body',name='blade%d'%i,pos=mm([69.,-h*25.424,6.2702 if h==1 else 6.2703]),
                     quat=(.7071067811865476,0,-.7071067811865476,0),gravcomp='0')
        node(parent,'inertial',mass=.00160,pos=mm([0,h*1.64,-4.6]),diaginertia=(4.2e-8,4.7e-8,9.8e-9))
        def add(n,v,d,pad=False):
            g=node(parent,'geom',name=n+str(i),type='box',pos=mm(v),size=mm(d)*.5,group=3,
                mass=0,contype=TOOL,conaffinity=PART|BOARD|BUSH|LEDGE,condim=4,friction=(c.pad_mu if pad else .31,.00052,.00001),
                solref=(c.pad_tau if pad else .00028,1.),solimp=(c.pad_imp if pad else .96,.998,.000026),
                priority=1 if pad else 0)
        add('stock',[0,h*1.77,-2.39],[7.6,2.22,2.46])
        add('shank',[0,h*1.08,-8.42],[4.,1.24,9.70])
        add('grip',[0,h*.23,-REACH],[3.90,.46,1.98],True)
        add('heel',[0,h*1.08,-13.57],[3.90,1.24,.84])
def target(a,c,t):
    def box(n,b,d,cat=BOARD,mask=ALL,mu=.41,angle=0.):
        b=np.array(b);d=np.array(d)
        a.box(t,n,b-d*.5,b+d*.5,cat,mask,mu,euler=(0,0,np.deg2rad(angle)))
    # Exact convex annular sectors. All six holes are open for their full thickness.
    ang=np.arange(c.sides+1)*2*pi/c.sides
    u=np.c_[np.cos(ang),np.sin(ang)]
    inside=u*c.diameter*.5
    outside=u*(1.27/np.abs(u).max(1))[:,None]
    for j,p in enumerate(PADS):
        for i in range(c.sides):
            vs=[(*q,z)for z in (-THICK,LAND)for q in p+np.vstack([inside[i:i+2],outside[i:i+2]])]
            a.prism(t,'barrel%d_%03d'%(j+1,i),vs,BUSH,PIN|POST,.21)
    # Separate bearing strips between holes, no triangle spans a target bore.
    for i,x in enumerate((-2.21,0.,2.21)):
        box('bearing%d'%i,[x,0.,.5*(LAND-THICK)],[.66 if i!=1 else 1.25,7.62,THICK+LAND],LEDGE,HOUSE|TOOL,.34)
    for j,y in enumerate((-3.48,-1.27,1.27,3.48)):
        box('rib%d'%j,[0.,y,-THICK*.5],[5.08,.57,THICK],LEDGE,HOUSE|TOOL,.34)
    # Panel outside the 5.08 x 7.62 target. Match the physical UNO asymmetric outline.
    panel=np.array([[0,0],[65.04,0],[66.04,1],[66.04,2.54],[68.58,5.08],[68.58,37.846],[66.04,40.386],[66.04,51.816],[64.516,53.34],[0,53.34]])-ORIGIN
    x0,y0=-ORIGIN
    x1,y1=np.array([68.58,53.34])-ORIGIN
    def rect(n,x,y,u,v):box(n,[(x+u)*.5,(y+v)*.5,-THICK*.5],[u-x,v-y,THICK])
    rect('board_l',x0,y0,-2.54,y1)
    rect('outer',2.54,-3.81,x1,3.81)
    def rim(n,v):
        a.prism(t,n,[(*u,z)for z in (-THICK,0.)for u in v],BOARD,ALL,.41)
    rect('board_b',-2.54,y0,65.04-ORIGIN[0],-3.81)
    rect('board_t',-2.54,3.81,64.516-ORIGIN[0],y1)
    rim('shoulder1',[[65.04-ORIGIN[0],-3.81],panel[1],panel[2],[66.04-ORIGIN[0],-3.81]])
    rim('shoulder2',[[66.04-ORIGIN[0],-3.81],panel[3],panel[4],[x1,-3.81]])
    rim('shoulder3',[[64.516-ORIGIN[0],3.81],panel[8],panel[7],[66.04-ORIGIN[0],3.81]])
    rim('shoulder4',[[66.04-ORIGIN[0],3.81],panel[6],panel[5],[x1,3.81]])
    for n,p,h,d in occupied():box('pkg_'+n,[*p,d[2]*.5],d,angle=h)
    for j,pt in enumerate(DOC['mounts']):
        p=np.array(pt['xy'])-ORIGIN
        a.geom(t,'support%d'%j,'cylinder',BOARD,ALL,.46,pos=mm([*p,-10.8]),size=mm([2.8,9.2]))
        if j!=0:a.geom(t,'bolt%d'%j,'cylinder',BOARD,ALL,.41,pos=mm([*p,1.14]),size=mm([2.65,1.14]))
    box('nest',[-31,0,-22.5],[93,76,5])
    box('anvil',[-31,0,-28],[102,86,6])
    box('backup',[-5.85,0,-10.8],[3.68,8.,18.4])
def feed(a,c,t):
    def box(n,b,d):
        b=np.array(b);d=np.array(d)
        a.box(t,n,b-d*.5,b+d*.5,BOARD,ALL,.41)
    # The nest supports only the moulding flange. No grip on the terminals.
    for i,s in enumerate([-1.,1.]):
        box('shelf%d'%i,[s*2.33,0,-2.2],[.96,8.24,4.4])
        box('guard%d'%i,[s*3.56,0,-1.88],[1.40,8.24,5.04])
    box('rail',[0.,0.,-12.20],[14,22.,15.60])
    box('block',[0.,0.,-23.5],[26,28,7.0])
    box('tab',[0.,0.,-29.],[47,41,4.])
def part(a,c,t):
    if not c.bend and not c.miss and c.pitch==PITCH and c.width==WIDTH:
        from engine.catalog import part as component
        source=component('electronics','icsp_header')
        a.assets.extend(source.findall('asset/*'))
        for geom in source.iter('geom'):
            geom.set('solref',f'{a.tau} 1.0')
        t.extend(n for n in source.find('worldbody/body') if n.tag!='freejoint')
        return
    # Rigid posts, chamfered entry, passive housing. Use exact end faces on the gripped sides.
    sizes=[];points=[];mass=[]
    def slab(p,d,m):sizes.append(mm(d));points.append(mm(p));mass.append(m)
    for i,p in enumerate(PADS):
        v=p*c.pitch/PITCH
        x,y=v
        h=c.width*.5
        bevel=.43
        u=1.27
        outline=np.array([[-u+bevel,-u],[u-bevel,-u],[u,-u+bevel],[u,u-bevel],[u-bevel,u],[-u+bevel,u],[-u,u-bevel],[-u,-u+bevel]])
        a.prism(t,'nylon%d'%i,[(*q,z)for z in [0.,H]for q in outline+p],HOUSE,BOARD|LEDGE|TOOL,.31)
        slab([*p,H*.5],[2.54,2.54,H],.0000192)
        if c.miss==i+1:continue
        bend=np.r_[c.bend_mm if i+1==c.bend else 0.,0.]
        for sign,k,ty in ((-1,'tail',PIN),(1,'post',POST)):
            if sign==-1:pts=[(0.,h,v),(-TAIL+TIP,h,v+bend*(1-TIP/TAIL)),(-TAIL,.145,v+bend)]
            else:pts=[(H,h,v),(TOP-TIP,h,v),(TOP,.145,v)]
            a.prism(t,k+str(i+1),[(*q,z)for z,r,j in pts for q in square(r)+j],ty,BOARD|BUSH|TOOL,.21)
        slab([*v,(TOP-TAIL)*.5],[c.width,c.width,TOP+TAIL],.00003635*(c.width/WIDTH)**2)
    mass=np.array(mass);xyz=np.array(points);center=mass@xyz/mass.sum();J=np.zeros((3,3))
    for m,r,d in zip(mass,xyz-center,sizes):
        J+=m*(np.eye(3)*(r@r)-np.outer(r,r)+np.diag(d@d-d*d)/12.)
    node(t,'inertial',mass=sum(mass),pos=center,fullinertia=(*np.diag(J),J[0,1],J[0,2],J[1,2]))
def scene(c):
    c.check();r=robot();mountings(r,c.hand,c)
    a=Structure(c.step,root=r,stiff=c.metal_tau)
    r.find('option').attrib.update(iterations='70',impratio=str(c.ratio),ccd_tolerance='3.e-11',tolerance='1.e-10')
    for g in r.findall('.//worldbody//geom'):
        if g.get('contype')==str(ROBOT):g.set('conaffinity',str(PART|BOARD|LEDGE|BUSH))
    rot=(0.,0.,np.deg2rad(c.angle))
    target(a,c,body(a.w,'board',c.at,rot))
    feed(a,c,body(a.w,'magazine',c.world(c.src),rot))
    a.box(a.w,'mat',[112,-438.5,0],[696,438.5,2],BOARD,ALL,.61)
    a.box(a.w,'desk',[-94,-676,-25],[891,710,0],BOARD,ALL,.47)
    start=c.src+np.r_[c.source_x,c.source_y,.008]
    h=body(a.w,'header',c.world(start),(0.,0.,np.deg2rad(c.angle+c.head_yaw)))
    node(h,'freejoint',name='component');part(a,c,h)
    return xml.tostring(r,encoding='unicode')
class Station:
 def __init__(self,c=Config()):
    self.c=c;self.R=c.R
    self.xml=scene(c)
    self.m=m=mj.MjModel.from_xml_string(self.xml)
    self.d=mj.MjData(m);self.a=i=0 if c.hand=='L'else 8
    self.active=slice(i,i+8);self.rest=slice(8-i,16-i)
    self.tip='left_tcp'if i==0 else 'right_tcp'
    assert m.nq==23 and m.nu==16 and m.neq==0 and np.all(m.cam_bodyid>0)
    assert m.joint('component').qposadr.item()==16 and m.body_gravcomp[m.body('header').id]==0.
    self.names=[m.geom(k).name for k in range(m.ngeom)]
    self.reset()
 def reset(self,open_mm=10.3):
    d=self.d;m=self.m;c=self.c
    mj.mj_resetData(m,d)
    d.qpos[self.rest]=parked('R'if self.a==0 else'L')
    d.qpos[self.active]=c.joints(c.src+vector(18.),open_mm)
    d.ctrl[:]=d.qpos[:16];mj.mj_forward(m,d)
    assert np.all(d.ctrl>=m.actuator_ctrlrange[:,0])and np.all(d.ctrl<=m.actuator_ctrlrange[:,1])
 def pose(self):
    q=self.d.qpos
    return self.R.T@(q[16:19]*1.e3-self.c.at),self.R.T@Rot.from_quat(np.roll(q[19:23],-1)).as_matrix()
 def local(self):return self.R.T@(self.d.site(self.tip).xpos*1.e3-self.c.at)-vector(REACH+H/2)
 def contacts(self):
    return [(self.names[i],self.names[j],round(-v*1.e6,3))for (i,j),v in zip(self.d.contact.geom,self.d.contact.dist)]
if __name__=='__main__':
    s=Station();m=s.m;d=s.d;c=s.c
    print(m.ngeom,m.nmeshface,m.nq,m.nv,m.body('header').mass)
    for k in (0,500,3000):
        if k:mj.mj_step(m,d,nstep=k)
        print(d.time,s.pose(),s.local(),s.contacts()[:6],d.warning.number)
        for j in (0,1):print(c.R.T@(d.body('blade%d'%j).xpos*1.e3-c.at)-s.local())
