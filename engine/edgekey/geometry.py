"""A passive card-edge connector, two combs of registered contacts and a rotating retention cam."""
from .form import *
from ethernet.mechanics import mj,mm,node,body,xml,Structure
from flexlock.fixture import inertia
HOUSING,PCB,KEYWAY,SPRING,CORE,PAD,CHIP,LOCK,PIN,HOLD,PUSH,NEAR,OTHER=(1<<k for k in range(13))
FIXED=HOUSING|PCB|KEYWAY|PIN
SSD=CORE|PAD|CHIP
END=HOLD|PUSH|NEAR|OTHER
TGT=FIXED|LOCK|SPRING|SSD

def addrot(b,R):
    b.attrib.pop('euler',None)
    b.set('quat',' '.join(map(str,np.roll(Rot.from_matrix(R).as_quat(),1))))
def toolpose(c,f,ang):
    return np.asarray(f)-c.grip*axis(ang)
def pin_angle(c,t):return math.radians(c.open-t)

class Geometry(Structure):
    def __init__(self,c,root=None):
        c.check();self.c=c
        super().__init__(c.step,root=root,stiff=max(c.tau,2.35*c.step)*1.e-6)
        self.root.set('model','80 mm M Key service fixture')
        self.root.find('option').attrib.update(iterations='60',tolerance='1e-10',ccd_tolerance='1e-10',impratio='5',jacobian='sparse')
    def geom(self,p,name,ty,cat,other,mu=.25,**kw):
        e=super().geom(p,name,ty,cat,other,mu,**kw)
        e.set('solimp','.963 .9993 .000023 .5 2')
        if cat==HOLD:
            e.set('priority','1');e.set('solimp','.90 .98 .000102 .5 2');e.set('solref','.00041 1')
        return e
    def wall(self,p,name,poly,y,h,*args):
        self.prism(p,name,[(x,k,z)for x,z in poly for k in (y,h)],*args)
    def outline(self,p,name,poly,z,h,*args):
        self.prism(p,name,[(x,y,k)for x,y in poly for k in (z,h)],*args)
    def round(self,p,name,x,y,lo,hi,r,*args):
        self.geom(p,name,'cylinder',*args,pos=mm([x,y,.5*(hi+lo)]),size=mm([r,.5*abs(hi-lo)]))
    def socket(self,p):
        c=self.c
        self.box(p,'host',[-88,-19,-1.60],[18,19,0],PCB,SSD|END,.32)
        # Section C-2199230. Keep the cavity below the nominal throat to allow angled insertion.
        r=c.slot/2
        for i,(start,end) in enumerate(FLOOR):
            self.wall(p,'bed%d'%i,[(start[0],.33),start,end,(end[0],.33)],-r,r,HOUSING,SSD|END,.23)
        for i,(start,end)in enumerate(CAP):
            self.wall(p,'ceiling%d'%i,[(start[0],4.164),start,end,(end[0],4.164)],-r,r,HOUSING,SSD|END,.23)
        self.box(p,'stopbase',[0.,-r,.33],[3.49,r,2.952],HOUSING,SSD|END,.23)
        self.wall(p,'backwall',[(0.,2.952),(.091,3.09),(.091,4.164),(3.49,4.164),(3.49,2.952)],-r,r,HOUSING,SSD|END,.23)
        for j,s in enumerate([-1.,1.]):
            prof=[(-3.02,s*(r+.145)),(-2.758,s*r),(3.49,s*r),(3.49,s*10.95),(-3.02,s*10.95)]
            self.outline(p,'endcap%d'%j,prof,.31,4.164,HOUSING,SSD|END)
            self.box(p,'wing%d'%j,[-4.25,10.93*s,.31],[-3.02,s*r,2.48],HOUSING,SSD|END)
            self.box(p,'gull%d'%j,[1.5,9.9*s,0.],[3.43,10.95*s,.33],HOUSING,SSD|END)
        t=c.peg_w*.5
        poly=[(-3.0,KEY-t+.087),(-2.81,KEY-t),(0.,KEY-t),(0.,KEY+t),(-2.81,KEY+t),(-3.,KEY+t-.087)]
        self.outline(p,'locator',poly,2.,4.155,KEYWAY,SSD|END,.22)
        for n,y,k in PINS:
            if n==c.missing:continue
            x,z=(-.936,3.219) if k==1 else(-1.892,2.741)
            radius=.151
            # Separate unloaded crown heights. Each bank has its own deflection along the local normal.
            u=body(p,'blade%02d'%n,[x,y,z+k*radius])
            weight=7.8e-6
            inertia(u,weight,(0.,0.,0.),.43,.27,.41)
            rate=1000*c.force
            node(u,'joint',name='leaf%02d'%n,type='slide',axis=(0,0,k),range=mm([-.09,.49]),
                stiffness=rate,damping=2*.78*math.sqrt(rate*weight),solreflimit=(.00022,1.))
            self.geom(u,'point%02d'%n,'capsule',SPRING,SSD|END,c.mu,fromto=mm([0,-.04,0,0,.04,0]),size=mm([radius]))
    def latch(self,p):
        c=self.c;x,y,_=c.pivot
        self.round(p,'boss',x,y,.021,c.rack_z,2.66,PIN,SSD|END,.34)
        self.round(p,'axle',x,y,c.rack_z,4.28,1.33,PIN,SSD|END,.26)
        arm=body(p,'retainer',c.pivot,[0.,0.,math.radians(c.open)])
        inertia(arm,.000315,[1.2,0.,4.31],6.09,2.48,2.63)
        node(arm,'joint',name='turn',type='hinge',axis=(0,0,-1),range=[0.,math.radians(c.swing)],
             frictionloss=.00012,damping=8.3e-5,armature=1.6e-8,solreflimit=(.000268,1.),solreffriction=(.00032,1.))
        self.round(arm,'hub',0.,0.,3.576,5.05,1.47,LOCK,SSD|END,.22)
        self.box(arm,'lever',[.62,-.696,3.98],[4.48,.696,5.015],LOCK,SSD|END,.23)
        self.round(arm,'post',3.80,0.,5.012,6.667,.764,LOCK,SSD|END,.32)
        u=body(arm,'shoe',[2.326,0.,c.cam_z+.413])
        inertia(u,.000047,(0.,0.,.073),.72,1.05,.841)
        k=c.cam_rate*1.e3
        node(u,'joint',name='leaf_cam',type='slide',axis=(0.,0.,1.),range=mm([-.045,.26]),stiffness=k,
             damping=2*.73*math.sqrt(k*.000047),solreflimit=(.000235,1.))
        self.geom(u,'shoe_contact','capsule',LOCK,SSD|END,.18,fromto=mm([0.,-.16,0.,0.,.16,0.]),size=mm([.413]))
    def card(self,p):
        c=self.c;g=c.thickness/2;h=g-c.plated;w=c.width/2;l=c.rear_r
        core=(CORE,FIXED|LOCK|END|SPRING,.23)
        # The semicircle is empty. A smooth segmented inner edge catches a misplaced pilot pin.
        self.box(p,'spine',[-76.65,-w,-g],[-4.,w,g],*core)
        for i,s in enumerate([-1.,1.]):
            self.box(p,'rear%d'%i,[-80.,s*l,-g],[-76.65,s*w,g],*core)
        theta=np.linspace(-np.pi/2.,np.pi/2.,33)
        for i,(u,v)in enumerate(zip(theta,theta[1:])):
            def xy(a):return (-80.+l*np.cos(a),l*np.sin(a))
            b,d=xy(u),xy(v)
            self.outline(p,'scallop%02d'%i,[b,(-76.65,b[1]),(-76.65,d[1]),d],-g,g,*core)
        r=c.opening*.5
        cuts=sorted(([KEY]if 'M'in c.key else[])+([5.625]if 'B'in c.key else[]))
        y=-c.edge/2
        for i,m in enumerate(cuts+[c.edge/2+r]):
            profil=[(-4.,-h),(-.30,-h),(0.,-g+.30*math.tan(math.radians(20.))),
                    (0.,g-.30*math.tan(math.radians(20.))),(-.30,h),(-4.,h)]
            self.wall(p,'tab%d'%i,profil,y,m-r,*core)
            # Align the 20-deg bevel to the outer datum of the plated board. Keep leading corners rounded.
            for k in (-1,1):
                self.wall(p,'bevel%d_%d'%(i,k),[(-.484,k*h),(-.484,k*g),(-.3,k*g),(0.,k*(g-.30*math.tan(math.radians(20.)))),(-.3,k*h)],y,m-r,*core)
            y=m+r
            if i>=len(cuts):break
            # Slot at 3.20 deep straight; slot root approximated with 16 chords.
            for j,(a,b)in enumerate(zip(np.linspace(-np.pi/2,np.pi/2,17),np.linspace(-np.pi/2,np.pi/2,17)[1:])):
                u,v=(-3.2-r*np.cos(a),m+r*np.sin(a)),(-3.2-r*np.cos(b),m+r*np.sin(b))
                self.outline(p,f'root{i}_{j}',[(-4.,u[1]),u,v,(-4.,v[1])],-h,h,*core)
        for n,y,s in pinlist(c.key):
            # A lead-in ramp protects the front edge of each plated land from catching on the crown.
            length=3.958 if n in (1,75,3,73)else 2.48
            self.wall(p,'pad%02d'%n,[(-length,h*s),(-length,g*s),(-.498,s*g),(-.424,s*h)],y-.175,y+.175,
               PAD,FIXED|SPRING|LOCK|END,c.mu)
        for j,(x,a,b,d)in enumerate([(-13.34,14.8,13.4,.901),(-33.4,18.6,14.08,1.214),(-53.91,18.6,14.08,1.214)]):
            self.box(p,'ic%d'%j,[x-a*.5,-b*.5,g],[x+a*.5,b*.5,g+d],CHIP,FIXED|LOCK|END)
        for j,(x,y,l,h0,hh)in enumerate([(-9.521,8.30,4.56,1.81,.714),(-18.303,-8.433,4.25,1.64,.77),
                                                (-68.93,-1.979,6.45,7.9,.79),(-68.617,5.003,5.698,3.58,.907)]):
            self.box(p,'pm%d'%j,[x-l*.5,y-h0*.5,g],[x+l*.5,y+h0*.5,g+hh],CHIP,FIXED|LOCK|END)
    def tray(self,p):
        c=self.c;x,y,z=c.source;lo=z-.40-.012
        for j,v in enumerate([-8.5,-66.9]):
            self.box(p,'nest%d'%j,[x+v-3.4,y-9.8,-1.6],[x+v+3.4,y+9.8,lo],PCB,END|SSD,.45)
            for i,s in enumerate([-1.,1.]):
                self.box(p,f'rail{j}{i}',[x+v-3.2,y+s*11.41,-1.6],[x+v+3.2,y+s*12.95,lo+.49],PCB,END|SSD,.4)
        self.box(p,'rear_fence',[x-83.,y-9.,-1.6],[x-80.66,y+9.,lo+.41],PCB,END|SSD)
        self.box(p,'cassette',[x-85,y-14,-5.],[x+4,y+14,-1.6],PCB,END|SSD)
    def clamp(self,p,i):
        s=1-2*i
        for j,xc in enumerate([-16.,16.]):
            # Local pad face at zero, normal inward. Four independently observed support areas.
            self.box(p,'edge%d%d'%(i,j),[xc-2.45,0.,-.838],[xc+2.45,s*1.37,1.89],
              HOLD,FIXED|SPRING|SSD|LOCK|PUSH|OTHER,self.c.tool)
        self.box(p,'bridge%d'%i,[-18.47,.77*s,1.85],[18.47,3.11*s,5.57],
                 HOLD,FIXED|SPRING|SSD|LOCK|PUSH|OTHER,.4)
    def rod(self,p):
        self.geom(p,'pusher','capsule',PUSH,SSD|HOLD|LOCK|FIXED|NEAR|SPRING,.26,
              fromto=mm([0.,0.,.76,0.,0.,7.52]),size=mm([.683]))
    def free(self,origin,pitch=0.,root=None,yaw=0.):
        c=self.c
        p=body(self.w,'card',c.world(origin) if root else origin)
        v=Rz(yaw)@Ry(pitch)@np.diag([1,c.side,c.side])
        addrot(p,c.R@v if root else v)
        node(p,'freejoint',name='free_card')
        inertia(p,c.board_mass,[-39.245,-.069,.378],77.9,20.98,1.75)
        self.card(p);return p
    def model(self):
        m=mj.MjModel.from_xml_string(xml.tostring(self.root,encoding='unicode'))
        assert not m.neq
        return m
