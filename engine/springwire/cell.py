"""Complete unpowered PT workcell. The free termination has one shape over the first 29 mm.
Tail links use three passive bending and torsion coordinates each. No wire actuator.
"""
from .layout import *
from scipy.spatial.transform import Rotation as Rot
from usbbay.station import robot,ROBOT as STOCK
@dataclass(frozen=True)
class Cell(Design):
    X:float=348.
    Y:float=0.
    Z:float=58.
    yaw:float=90.
    ltheta:float=17.
    rtheta:float=-39.
    slack:float=2.25
    drag:float=.00024
    collar_fit:float=.062
    restraint:float=.084
    pad_open:float=3.06
    slope:float=.52
    friction:float=.96
    pos:int=0
    row:int=17
    neighbours:int=1
    upper_tau:float=.000457
    @property
    def margin(self):return 2*self.pad_open+self.wire*math.hypot(self.slope,1.)
    @property
    def bay(self):return np.array([0.,-self.pos*self.pitch,0.])
    @property
    def tray_top(self):return self.length-.28
    @property
    def cable(self):
        pts=np.array([[0.,28.30],[.41,34.7],[3.71,41.57],[9.15,46.35],[16.1,48.16],
                 [24.58,48.11],[34.97,46.72],[46.23,43.58],[57.51,38.61],[68.82,32.74],
                 [80.55,27.3],[92.46,23.]])
        return np.stack((pts[:,0],np.zeros(len(pts)),pts[:,1]),axis=-1)
    def validate(self):
        super().validate()
        assert self.neighbours in (0,1)and self.pos in (-2,-1,0,1,2)
        assert self.Z>45. and self.slot[2]>=6. and self.pen[2]>20.
        assert self.lsign**2==self.rsign**2==1 and self.slack>0. and self.drag>0.
        assert 8.<self.margin<10. and 0.<self.slope<.7
class Bench(Section):
    def tool(self,p,i):
        c=self.c;L=c.R.T@c.orient(i)@TCP_AXES.T
        if not i:
            palm=dual.site('left_tcp').pos*1000.
            for j,link in enumerate(('left_link7','left_link8')):
                sign=c.lsign*(1-2*j)
                parent=self.root.find(".//body[@name='%s']"%link)
                home=palm-dual.body(link).pos*1000.-L.T@np.asarray(c.slot)
                carrier=body(parent,'sleeve%d'%j,home);carrier.set('gravcomp','1')
                addrot(carrier,L.T)
                inertia(carrier,.00246,[2.7,sign*.48,8.2],11.,6.,20.)
                node(carrier,'site',name='clip%d'%j,size=.0002)
                self.pads(carrier,sign,j)
        else:
            tcp=dual.site('right_tcp').pos*1000.
            v=body(p,'driver',tcp-L.T@np.asarray(c.pen))
            addrot(v,L.T);v.set('gravcomp','1')
            t=np.array(c.pen)
            inertia(v,.0121,t+[-11.,0.,11.],57.,11.,63.)
            node(v,'site',name='vertex',size=.00012)
            self.stylus(v)
    def setup(self):
        for g in self.root.findall('.//worldbody//geom'):
            if g.get('contype')!=str(STOCK):continue
            left='left' in ((g.get('name')or'')+(g.get('mesh')or''))
            g.set('contype',str(ARM if left else IDLE))
            g.set('conaffinity',str(SANDBOX|PART|(IDLE|PROBE if left else ARM|PAD)))
        self.tool(None,0)
        self.tool(self.root.find(".//body[@name='right_link16']"),1)
    def pads(self,p,s,j):
        c=self.c
        for k,z in enumerate((-2.97,2.97)):
            for i,side in enumerate((-1.,1.)):
                edge=1.78
                verts=[(x*side,y*s,z+h)for x in (.0,edge)for y in (-c.pad_open-c.slope*x,-.31)for h in (-1.79,1.79)]
                g=self.prism(p,'jaw%d%d%d'%(j,k,i),verts,PAD,SANDBOX|PART|IDLE|PROBE|PAD,c.friction)
                g.set('solref',f'{c.upper_tau} 1')
        self.box(p,'bridge%d'%j,[-2.47,-s*.28,-5.07],[2.60,2.13*s,5.07],ARM,SANDBOX|PART|IDLE|PROBE,.38)
        a=np.array(c.slot);x,_,z=a+Ry(c.ltheta)@[0.,0.,10.]
        self.wall(p,'shank%d'%j,[(-2.28,4.93),(2.60,4.93),(x+5.14,z+2.31),(x-5.08,z+2.31)],
            .35*s,2.11*s,ARM,SANDBOX|PART|IDLE|PROBE,.35)
    def stylus(self,p):
        c=self.c;t=np.array(c.pen);axis=Ry(c.rtheta)[:,2]
        path=[[0.,0.,.713],[0.,0.,7.2],[-11.2,0.,14.6],t.tolist(),(t+axis*67.).tolist()]
        for j,(a,b,r)in enumerate(zip(path,path[1:],[.713,1.174,2.434,4.072])):
            self.geom(p,'press%d'%j,'capsule',PROBE,SANDBOX|PART|ARM|PAD,.36,fromto=mm([*a,*b]),size=mm([r]))
    def incoming(self,world=False):
        c=self.c
        v=body(self.w,'ferrule',c.world(c.source)if world else c.source)
        if world:addrot(v,c.R)
        node(v,'freejoint',name='floating')
        inertia(v,.000556,[0.,0.,16.4],2.94,2.94,25.6)
        self.nose(v)
        self.geom(v,'insulation','cylinder',GRIP,SANDBOX|HAND,.82,pos=mm([0.,0.,(c.length+28.3)/2.]),size=mm([.5*c.wire,(28.3-c.length)/2.]))
        knot=c.cable
        for j,(a,b)in enumerate(zip(knot,knot[1:])):
            t=b-a;l=np.linalg.norm(t);r=c.wire*.5
            u=body(v,'line%d'%j,a if not j else prev)
            mass=l*.0000146;L=l*.001;R=r*.001
            shaft=t/l;U=mass*(.25*R*R+L*L/12.)*np.eye(3)
            M=U+(mass*R*R*.50-U[0,0])*np.outer(shaft,shaft)
            node(u,'inertial',mass=mass,pos=mm(t*.5),fullinertia=[*np.diag(M),M[0,1],M[0,2],M[1,2]])
            node(u,'joint',name='tail%d'%j,type='ball',stiffness=.000071*c.slack/L,damping=c.drag*math.sqrt(c.slack),
                 armature=4.e-9,limited='true',range=(.0,.76),solreflimit=(.00055,1.))
            self.geom(u,'segment%d'%j,'capsule',LINE,SANDBOX|HAND|LINE|CRIMP|BOOT,.35,fromto=mm([0.,0.,0.,*t]),size=mm([r]))
            prev=t;v=u
        node(v,'site',name='end',pos=mm(prev),size=.0002)
    def feeder(self,p):
        c=self.c;x,y,z=c.source
        v=body(p,'dispenser',[x,y,z])
        def part(key,a,b):
            self.box(v,'tray_'+key,a,b,WALL,HAND|PART,.24)
        part('stand',[-18.,-26.,3.-c.Z-z],[16.,28.,-2.22])
        part('die',[-5.8,-5.8,-2.22],[5.8,5.8,-.001])
        d=c.barrel*.5+c.restraint
        for j,s in enumerate((1.,-1.)):
            part('clampX%d'%j,[s*d,-5.8,-.001],[s*5.8,5.8,9.69])
            part('clampY%d'%j,[-d,s*d,-.001],[d,s*5.8,9.69])
        h=c.tray_top
        R=c.jacket*.5+c.collar_fit
        # Ring with a flared rim, clearance at both the crimp and the shoulder.
        n=20
        for j in range(n):
            vs=[]
            for k in (j,j+1):
                co,si=math.cos(k*math.tau/n),math.sin(k*math.tau/n)
                for t,r in ((9.69,R),(h-.484,R),(h,R+.504)):
                    for rho in (r/math.cos(math.pi/n),5.01):
                        vs.append((rho*co,rho*si,t))
            # Separate the straight section and the relief to preserve the concave bore.
            self.prism(v,'tray_tube%d'%j,vs[:4]+vs[6:10],WALL,HAND|PART,.255)
            self.prism(v,'tray_rim%d'%j,vs[2:6]+vs[8:],WALL,HAND|PART,.255)
    def neighbouring(self,p,k):
        # Prefix all rigid shapes, passive coordinates and asset names for a complete second mechanism.
        prefix=('plus'if k>0 else'minus')+str(abs(k))+'_'
        v=body(p,'alternative'+str(k),[0.,self.c.pitch*k,0])
        lo=len(self.assets)
        self.core(v)
        for o in v.iter():
            if o is not v and o.get('name'):o.set('name',prefix+o.get('name'))
            if o.get('mesh'):o.set('mesh',prefix+o.get('mesh'))
        for o in list(self.assets)[lo:]:
            o.set('name',prefix+o.get('name'))
        self.inlet(v,prefix)
    def bank(self,p):
        c=self.c;t=c.pitch
        def part(k,a,b,mask=NEAR):self.box(p,k,a,b,mask,HAND|PART,.34)
        # Labelled fuse and terminal carriers on a horizontal NS 35/7.5 rail.
        x=-18.44;ay=c.bay[1];left=ay-6.5*t;right=ay+6.5*t
        part('carrier',[x-22.,-61.,-36.8],[x+22.,61.,-29.3])
        for k in range(-6,7):
            i=k-c.pos;y=i*t
            off=-36.8+7.5
            part('back%d'%k,[x-24.3,y-t*.5,off],[x+10.46,y+t*.5,-1.1])
            if abs(i)>c.neighbours:
                part('closed%d'%k,[-7.98,y-t*.5,off],[4.84,y+t*.5,0.])
                part('numbered%d'%k,[-2.25,y-2.21,-.045],[2.19,y+2.21,.69])
            else:
                part('side%d'%k,[-7.98,y-t*.5,off],[4.84,y+t*.5,-17.37])
                part('wall%d'%k,[2.45,y-2.6,-17.37],[4.72,y+2.6,-7.84])
                part('cross%d'%k,[-7.98,y-2.6,-17.37],[-2.35,y+2.6,-9.01])
            part('id%d'%k,[-18.92,y-2.53,-1.13],[-9.12,y+2.53,.916])
            part('in%d'%k,[x-21.04,y-2.55,-1.13],[x-10.15,y+2.55,.0])
        for j,y in enumerate((left,right)):
            sign=1 if j else -1
            part('end%d'%j,[x-22.3,y,-29.3],[x+21.6,y+sign*8.,-1.4])
            part('marker%d'%j,[x-8.4,y+.85*sign,-1.45],[x+5.,y+sign*6.2,4.8])
        part('case',[-88.,-94.,2.-c.Z],[38.,94.,-36.8],FLOOR)
        part('lip',[-86.7,-93.5,-36.8],[-68.,93.5,-6.85],FLOOR)
        part('duct',[-66.1,-90.,-36.8],[-45.8,90.,-7.42],FLOOR)
        part('channel',[-42.,69.,-36.8],[32.6,89.,-10.64],FLOOR)
    def station(self,world=False):
        c=self.c
        if world:
            p=body(self.w,'cabinet',c.at);addrot(p,c.R)
            self.box(self.w,'mat',[111.,-428.,0.],[724.,424.,2.],FLOOR,PART|HAND,.51)
            self.box(self.w,'desk',[-94.,-676.,-25.],[891.,710.,0.],FLOOR,PART|HAND,.43)
        else:
            p=body(self.w,'cabinet')
            self.box(p,'mat',[-207.,-220.,-c.Z],[376.,220.,2.-c.Z],FLOOR,PART|HAND,.51)
        self.core(p);self.inlet(p)
        for k in range(1,c.neighbours+1):
            for i in (-k,k):self.neighbouring(p,i)
        self.feeder(p);self.bank(p);self.incoming(world)
        return p
