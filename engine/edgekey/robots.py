"""Two calibrated AC-One arms. The left clamps both bare edges. The right turns a passive latch by pushing a peg."""
from .geometry import *
from .gauge import striker,Motion,path,pose,Path,json,sys,perf_counter
from .grade import Watch,measures,sha
from usbbay.station import robot,solve,ROBOT
from precisionbench.servo import Servo,pack
from precisionbench import ProtocolSpec
from types import SimpleNamespace
from dataclasses import field

OUT=Path('experiments/edgekey/dual')
@dataclass(frozen=True)
class Setup(Design):
    X:float=404.
    Y:float=2.
    yaw:float=35.
    source:tuple=(-12.,43.,5.1)
    dx:float=9.
    dy:float=11.
    hl:float=28.
    neutral:float=0.
    reverse:bool=False
    ceiling:str='split'
    hr:float=31.
    bearing:float=-143.
    back:float=22.
    offset_y:float=22.
    def tcp(self,u):
        # jaw aperture is specified in mm, reference pose at the midline of the unmodified AC-One tool
        Q=self.R@Ry(u[3]-self.neutral)
        pt=self.world(toolpose(self,u[:3],u[3]))+Q@np.array([self.dx,self.dy,self.hl])
        return pt,Q@np.diag([1.,-1.,-1.]if self.reverse else[-1.,1.,-1.])
    def other(self,u):
        return self.world(u[5:])+Rz(self.bearing)@np.array([self.back,self.offset_y,self.hr])
    def start(self):return np.r_[np.array(self.source)+[0.,0.,22.],0.,31.,striker(self,0.,24.)]
    def home(self):return np.r_[np.array(self.source)+[23.,41.,58.],0.,38.,striker(self,0.,59.)+[-28.,-47.,0.]]
def toolset(a):
    c=a.c;doc=a.root
    for g in doc.findall('.//worldbody//geom'):
        if g.get('contype')!=str(ROBOT):continue
        left='left'in ((g.get('name')or'')+(g.get('mesh')or''))
        g.set('contype',str(NEAR if left else OTHER))
        g.set('conaffinity',str(TGT|((OTHER|PUSH)if left else(NEAR|HOLD))))
    for i,n in enumerate(('left_link8','left_link7')if c.reverse else('left_link7','left_link8')):
        s=1-2*i
        b=doc.find(".//body[@name='%s']"%n)
        flip=-1. if c.reverse else 1.
        v=body(b,'holder%d'%i,[69.+c.hl,(-s*25.424-c.dy)*flip,6.2702-c.dx*flip+i*.0001])
        addrot(v,Ry(-90.)@np.diag([flip,flip,1.])@Ry(c.neutral))
        v.set('gravcomp','1')
        tip=Ry(-c.neutral)@np.r_[c.dx,c.dy,c.hl]
        inertia(v,.00995,[tip[0]*.34,tip[1]*.46+1.3*s,tip[2]*.4],35.4,abs(tip[1])+4.26,c.hl)
        a.clamp(v,i)
        def beam(n,A,B,hx,hy):
            A=np.array(A);B=np.array(B);path=B-A
            h=np.linalg.norm(path)
            a.geom(v,n+str(i),'box',HOLD,TGT|PUSH|OTHER,.38,pos=mm(.5*(A+B)),size=mm([hx,hy,h*.5]),zaxis=path/h)
        end=tip+[0.,1.84*s,-5.3]
        beam('adapter',[.25,1.88*s,4.87],end,2.43,1.265)
        beam('finger_clip',tip+[0.,1.9*s,-8.67],tip+[0.,1.9*s,2.87],3.54,1.40)
        node(v,'site',name='mark%d'%i,pos=(0.,0.,0.),size=.00015)
    b=doc.find(".//body[@name='right_link16']")
    v=node(b,'body',name='stylus',pos=mm([152.97+c.hr,1.786+c.offset_y,c.back]),
           quat=(0.,.7071067811865476,0.,-.7071067811865476),gravcomp='1')
    inertia(v,.0195,[c.back*.78,c.offset_y*.78,c.hr+26.],max(c.back,12.),max(abs(c.offset_y),11.),c.hr+76.)
    mask=TGT|HOLD|NEAR
    a.rod(v)
    a.round(v,'shaft',0.,0.,5.33,c.hr-7.,1.247,PUSH,mask,.4)
    a.round(v,'ferrule',0.,0.,c.hr-11.5,c.hr-6.,2.98,PUSH,mask,.4)
    a.geom(v,'outrigger','box',PUSH,mask,.44,pos=mm([c.back*.5,c.offset_y*.5,c.hr-7.65]),
           size=mm([.5*math.hypot(c.back,c.offset_y)+2.25,3.22,3.26]),euler=(0.,0.,math.atan2(c.offset_y,c.back)))
    a.box(v,'attachment',[c.back-4.,c.offset_y-4.25,c.hr-10.],[c.back+4.,c.offset_y+4.25,c.hr+84.3],PUSH,mask,.3)
    node(v,'site',name='touch',size=.00014)
def carrier(a,p):
    c=a.c
    def slab(n,lo,hi):a.box(p,n,lo,hi,PCB,SSD|END,.35)
    slab('bedplate',[-102.,-25.,2.-c.Z],[24.,65.,11.-c.Z])
    for j,x in enumerate([-82.,13.5]):
        for k,y in enumerate([-14.3,14.3]):
            a.round(p,'spacer%d%d'%(j,k),x,y,11.-c.Z,-1.6,2.93,PCB,END|SSD)
            a.round(p,'bolt%d%d'%(j,k),x,y,0.,1.5,2.32,PCB,END|SSD)
    x,y,z=c.source
    slab('cradle_mount',[x-77.,y-11.,11.-c.Z],[x-6.,y+11.,-5.])
    slab('external',[8.85,-4.55,0.],[19.1,4.55,3.21])
    slab('qfn',[-36.,-17.47,0.],[-31.16,-12.6,.93])
    for j in range(2):
        slab('link%d'%j,[-58.,14.03+j*2.54,0.],[-42.76,16.57+j*2.54,2.55])
    for j in range(6):
        slab('pwm%d'%j,[5.1,-9.4+3.18*j,0.],[8.3,-7.85+3.18*j,.94])
    a.box(a.w,'vinyl',[112.,-438.5,0.],[696.,438.5,2.],PCB,SSD|END,.49)
    a.box(a.w,'desk',[-94.,-676.,-25.],[891.,710.,0.],PCB,SSD|END,.39)

class EdgeGeometry(Geometry):
    def socket(self,p):
        super().socket(p)
        if self.c.ceiling=='merged':
            from .ceil import one
            one(self,p)
        elif self.c.ceiling!='split':raise ValueError('upper wall variant')
    def tray(self,p):
        c=self.c;x,y,z=c.source;lo=z-c.thickness/2-.012
        # Thin non-conductive edge supports keep the inverted control clear of its surface mount parts.
        for j,v in enumerate([-8.5,-66.9]):
            for i,s in enumerate([-1.,1.]):
                self.box(p,f'nest{j}{i}',[x+v-3.4,y+s*9.52,-1.6],[x+v+3.4,y+s*10.83,lo],PCB,END|SSD,.45)
                self.box(p,f'rail{j}{i}',[x+v-3.2,y+s*11.41,-1.6],[x+v+3.2,y+s*12.95,lo+.49],PCB,END|SSD,.4)
        self.box(p,'rear_fence',[x-83.,y-9.,-1.6],[x-80.66,y+9.,lo+.41],PCB,END|SSD)
        self.box(p,'cassette',[x-85,y-14,-5.],[x+4,y+14,-1.6],PCB,END|SSD)
class Pair:
    def __init__(self,c=Setup(),home=True):
        self.c=c;self.home=home
        root=robot();a=EdgeGeometry(c,root)
        toolset(a);p=body(a.w,'fixture',c.at,[0.,0.,math.radians(c.yaw)])
        a.socket(p);a.latch(p);a.tray(p);carrier(a,p)
        a.free(c.source,root=True)
        self.xml=xml.tostring(root,encoding='unicode')
        self.m=m=a.model();self.d=d=mj.MjData(m)
        self.index=int(m.joint('free_card').qposadr[0]);self.names=[m.geom(i).name for i in range(m.ngeom)]
        assert m.nu==16 and not m.neq and np.all(m.actuator_trnid[:,0]==np.arange(16))
        assert not any(m.body_gravcomp[m.body(n).id]for n in ('card','retainer','shoe'))
        self.ik=Servo(SimpleNamespace(m=m,d=d,a=0,tip='left_tcp'),ProtocolSpec(command='joint',cameras=(),observation='proprio',hz=100))
        self.reset()
    def control(self,u,previous=None):
        c=self.c;pt,Q=c.tcp(u)
        q=solve(pt,'L',math.radians(c.yaw-180.*c.reverse),u[4])[:6]if previous is None else previous[:6]
        L=self.ik.solve_fixture(pt*.001-self.ik.base,Q,q)
        R=solve(c.other(u),'R',math.radians(c.bearing+180.),22.)
        ctrl=np.r_[pack(L,u[4]*.001),R]
        if np.any(ctrl<self.m.actuator_ctrlrange[:,0])or np.any(ctrl>self.m.actuator_ctrlrange[:,1]):raise ValueError(('out of bounds',u.round(4),ctrl.round(5)))
        return ctrl
    def reset(self):
        m,d=self.m,self.d;mj.mj_resetData(m,d)
        self.place(self.c.home()if self.home else self.c.start())
    def place(self,u):
        q=self.control(u);self.d.qpos[:16]=q;self.d.ctrl[:]=q
        mj.mj_forward(self.m,self.d)
    def tools(self):
        c=self.c;d=self.d
        a,b,t=[c.R.T@(1.e3*d.site(k).xpos-c.at) for k in ('mark0','mark1','touch')]
        Q=c.R.T@d.site('mark0').xmat.reshape(3,3)
        y=Rot.from_matrix(Q).as_euler('xyz',degrees=True)
        return np.r_[.5*(a+b)+c.grip*Q[:,0],y[1],(a-b)@Q[:,1],t]
    def collisions(self):
        return {self.names[i]+'/'+self.names[j]:round(float(-g*1.e6),1)for (i,j),g in zip(self.d.contact.geom,self.d.contact.dist) if max(self.m.geom_contype[[i,j]])>=HOLD}
    def pose(self):return pose(self.c,self.d,True)

def dry(c,detail=False):
    x=Pair(c);m=x.m;d=x.d
    limits=np.full(16,1.e3)
    bound=[c.home(),c.start()]
    plan=list(path(c,Motion(pace=.1,dt=.001,tight=22.)))
    name='';obs=[];err=0.
    for k,u in [('home',bound[0]),('start',bound[1])]+plan[::3]+[plan[-1]]:
        try:x.place(u)
        except Exception as e:raise RuntimeError((k,np.round(u,3).tolist(),e))
        err=max(err,float(abs(x.tools()-u).max()))
        hits=x.collisions()
        if hits:obs.append((k,hits))
        s=d.ctrl
        gap=np.minimum(s-m.actuator_ctrlrange[:,0],m.actuator_ctrlrange[:,1]-s)
        limits=np.minimum(limits,gap)
        if detail and k!=name:print(k,'u',u.round(3),'hit',hits,'s',d.ctrl[:6].round(3),flush=True)
        name=k
    return err,limits.reshape(2,8)[:,:6].min(),len(obs),obs[:2]
if __name__=='__main__':
    print(dry(Setup(**(json.loads(sys.argv[1])if len(sys.argv)>1 else {})),True))
