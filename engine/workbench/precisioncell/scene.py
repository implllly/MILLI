"""Parametric AC-One workcells. Internal drawing dimensions in mm and radians.
The dynamic simulation uses SI units. Every interaction is by mechanical contact.
"""
from model_paths import model_path
from pathlib import Path
from dataclasses import dataclass
from xml.etree import ElementTree as X
import json,math
from math import sin,cos,pi,radians
import numpy as np
import mujoco as mj
from .programs import streams
DATA=Path(__file__).resolve().parent/'data'
from robot_views import AC_VIEWS, complete_parked_left
_mounted=json.loads((DATA/'dual.json').read_text())
CAMERAS={name:_mounted[name] for name in AC_VIEWS}
BASE_XML=X.tostring(complete_parked_left(X.parse(DATA/'robot.xml').getroot(),DATA),encoding='unicode')
RGB={'red':'#ce453d','blue':'#1d72c8','gold':'#d49a39','green':'#30a571','teal':'#139da6','fuse':'#ed7d28','ivory':'#f1eee0','ink':'#172b38','navy':'#344a55','foot':'#0f1d24','steel':'#9ea8ae','warm':'#b9a792','wire':'#565f67','mint':'#95cdb9','plate':'#334a52','amber':'#fcb854','black':'#10161c','silver':'#c3cbd2'}
def rgba(c):
    h=RGB.get(c,c).strip('#')
    return tuple(int(h[i:i+2],16)/255 for i in (0,2,4))+(1.,)
def add(p,k,**kw):
    def st(x):
        if isinstance(x,(list,np.ndarray,tuple)):return " ".join(map(str,x))
        return str(x)
    return X.SubElement(p,k,{u:st(v) for u,v in kw.items() if v is not None})
def R(a):return np.array([[cos(a),-sin(a),0],[sin(a),cos(a),0],[0.,0.,1.]])
def v(*x):return np.array(x,dtype=float)
def vec(x):return np.asarray(x,dtype=float)
def xy(p):return vec(p)[:2]
def z(a):return v(0.,0.,a)
def tf(p,a,d):return vec(p)+R(a)@vec(d)
def yaw(rot):return math.atan2(rot[1,0],rot[0,0])
def angle(a,period=2*pi):return (a+period/2)%period-period/2
def body(w,n,p,a=0):
    return add(w,'body',name=n,pos=vec(p)*.001,euler=(0,0,a))
def geom(b,tp,dim,p,c,a=0,m=0,n=None,*,mu=.83,vis=False,mat=None,**kw):
    q=dict(name=n,type=tp,size=vec(dim)*.001,pos=vec(p)*.001,euler=(0,0,a),mass=m*.001,
        material=mat,rgba=rgba(c) if mat is None else None)
    if vis:q.update(contype=0,conaffinity=0,group=2)
    else:q.update(friction=(mu,.00035,.00003),solref=(.002,1),solimp=(.97,.995,.0003),condim=4)
    q.update(kw)
    return add(b,'geom',**q)
def box(b,p,d,c,*args,**kw):return geom(b,'box',vec(d)*.5,p,c,*args,**kw)
def cyl(b,p,r,h,c,*args,**kw):return geom(b,'cylinder',(r,h/2),p,c,*args,**kw)
def ring(b,p,ro,ri,h,c,a=0,m=0,num=20,vis=True,mu=.85):
    # Hollow annulus, built from touching sectors. The inner diameter is free.
    for k in range(num):
        u=a+2*pi*k/num
        box(b,tf(p,u,((ri+ro)/2,0,0)),(ro-ri,2*ro*math.tan(pi/num),h),c,u,m/num,vis=vis,mu=mu)
def frame(b,p,w,d,t,h,c,a=0,vis=True):
    for j in (-1,1):
        box(b,tf(p,a,(j*(w+t)/2,0,0)),(t,d+2*t,h),c,a,vis=vis)
        box(b,tf(p,a,(0,j*(d+t)/2,0)),(w,t,h),c,a,vis=vis)
def bolt(b,p,r=1.9):
    cyl(b,p,r,.46,'steel',vis=True)
    box(b,vec(p)+z(.25),(1.25*r,.6,.12),'foot',-.7,vis=True)
@dataclass
class Item:
    name:str
    kind:str
    width:float
    height:float
    at:np.ndarray
    a:float
    grasp:float  # TCP height relative to body centre
    radius:float=0.
    q0:float=0.
    axis:object=None

@dataclass
class Site:
    at:np.ndarray
    a:float
    tol:float
    support:tuple=('bench',)
    angular:float=0.
    def copy(self):return Site(self.at.copy(),self.a,self.tol,self.support,self.angular)

class Scene:
    robot_xml=BASE_XML
    cameras=CAMERAS
    actuators=8
    def __init__(self,task,split,index,level=1):
        if level not in (0,1,2):raise ValueError("level must be 0, 1 or 2")
        self.task=task;self.split=split;self.index=index;self.level=level
        gen=lambda s:streams(task,split,index,s)
        self.r=gen('base')
        mech=gen('mechanics');lay=gen('layout');vis=gen('appearance')
        self.hard=split in ('layout','combined','challenge_debug')
        self.mech=split in ('mechanics','combined','challenge_debug')
        self.look=split in ('appearance','combined','challenge_debug')
        self.lamp=vis.uniform(.83,1.) if not self.look else vis.uniform(.55,.74)
        self.warm=vis.uniform(-.05,.05) if not self.look else vis.choice([-1.,1.])*vis.uniform(.15,.27)
        self.variation=int(vis.integers(4))
        self.mass=mech.uniform(.90,1.10) if not self.mech else mech.uniform(1.28,1.68)
        self.mu=mech.uniform(.74,.92) if not self.mech else mech.uniform(.43,.60)
        self.center=v(366+lay.uniform(-4,4),-71+lay.uniform(-5,5),9.)
        self.phi=radians(lay.uniform(2,9))
        if self.hard:
            self.center+=v(lay.choice([-1,1])*lay.uniform(4,7),-lay.uniform(8,15),0)
            self.phi=radians(lay.uniform(15,21) if lay.random()<.57 else -lay.uniform(6,10))
        self.root=X.fromstring(self.robot_xml);self.w=self.root.find('worldbody')
        self.b=body(self.w,'bench',self.center,self.phi)
        self.items={};self.sites={};self.init={};self.travel={}
        self.ic=task.initial
        self.board()
        if task.scene in ('hanoi','case','harness'):
            from . import mechanisms
            getattr(mechanisms,task.scene)(self)
        else:getattr(self,'make_'+task.scene)()
        for g in task.goals:
            assert g.part in self.items
            assert g.dest in self.sites or g.dest.startswith("top_") or g.op in ("spin","slide","press","hinge","duo","guard")
    def at(self,x,y,h=0.):return tf(self.center,self.phi,(x,y,h))
    def local(self,p):return R(-self.phi)@(vec(p)-self.center)
    def jitter(self,n=2.):return np.r_[self.r.uniform(-n,n,2),0.]
    def site(self,n,p,a=0,tol=6,support=('bench',),angular=0):
        self.sites[n]=Site(self.center+R(self.phi)@p,self.phi+a,tol,tuple(support),angular)
        return self.sites[n]
    def board(self):
        b=self.b
        box(self.w,(398.5,17,-12.5),(985,1386,25),'ivory',n='table',mu=.6)
        box(b,(0,0,-5),(181,211,8),'wire',n='frame')
        col=['#34505b','#3f5152','#3a4a5a','#364f53'][self.variation] if not self.look else ['#795d50','#b4b5ad','#4a4752','#665c50'][self.variation]
        box(b,(0,0,-.5),(179,209,1),col,n='mat',mu=.44 if self.mech else .56)
        for x in (-85,85):
            for y in (-100,100):bolt(b,(x,y,.12),2.4)
            for k in range(-17,18):
                h=4 if k%5==0 else 2 if k%2==0 else 1
                box(b,(x,k*5,.04),(h,.32,.08),'#95a7a8',vis=True)
        for y in (-99,99):
            box(b,(0,y,.04),(145,.32,.08),'#829596',vis=True)
        if self.look:
            for j,x in enumerate((-57,-26,20,54)):
                for sign in (-1,1):
                    p=(x,sign*93,1.65)
                    if (j+sign)%3:ring(b,p,4.1,2.,3.2,'steel',num=8,vis=False)
                    else:box(b,p,(11,6,3.3),('red','gold')[sign>0],.14)
    def mount(self,name,shape,p,size,col,mass,a=0.,grasp=0.,radius=0):
        if self.split=='objects':
            from .parts import replace
            size,mass=replace(self,name,size,mass)
        x,y,h=size
        c=self.center+R(self.phi)@(vec(p)+z(.5*h+.018))
        b=body(self.w,name,c,self.phi+a);add(b,'freejoint',name=name+'_free')
        self.items[name]=Item(name,shape,y,h,c,self.phi+a,grasp,radius)
        mw=mass*self.mass;mu=self.mu
        if shape=='box':
            box(b,(0,0,0),size,col,m=mw,mu=mu)
            frame(b,(0,0,h/2+.032),x-4,y-4,.56,.064,'ivory')
            box(b,(x*.18,0,h/2+.04),(x*.19,.98,.08),'ivory',vis=True)
        elif shape=='disk':
            cyl(b,(0,0,0),x/2,h,col,m=mw,mu=mu)
            ring(b,(0,0,h/2+.055),x/2-1.5,x/2-2.3,.11,'ivory')
            cyl(b,(0,0,h/2+.06),1.15,.13,'ivory',vis=True)
        elif shape in ('hex','ring'):
            k=6 if shape=='hex' else 16
            ring(b,[0,0,0],y/2,radius,h,col,pi/2,mw,k,False,mu)
            ring(b,(0,0,h/2+.042),radius+1.,radius,.084,'#ffdd8d',pi/2,num=k)
        else:raise ValueError(shape)
        return b

    def make_sort(self):
        b=self.b
        pieces=['red','blue','gold']
        docks=['square','circle','tray']
        # Left/right mirror changes the observed spatial relation without moving cameras.
        k=self.r.choice([-1,1])
        homes=[v(-k*36,y,0)+self.jitter(3) for y in self.r.permutation([-60,0,60])]
        sites=[v(k*36,y,0)+self.jitter(2) for y in self.r.permutation([-60,0,60])]
        for dock,p in zip(docks,sites):
            self.site(dock,p,tol=(8,6,4)[self.level])
            if dock=='circle':ring(b,p+z(.075),21,19,.15,'ivory')
            elif dock=='square':frame(b,p+z(.08),36,36,1.8,.16,'ivory')
            elif dock=='tray':
                frame(b,p+z(3),38,38,3,6,'steel',vis=False)
                frame(b,p+z(6.1),39,39,1,.2,'ivory')
        for i,(part,dock,p)in enumerate(zip(pieces,docks,homes)):
            frame(b,p+z(.04),28,28,1.6,.08,part)
            self.site('home_'+part,p)
            rest=sites[i] if self.ic=='packed' else p
            self.mount(part,['box','disk','hex'][i],rest,[(22,20,21),(22,22,18),(22,22,18)][i],part,[20,15,26][i],radius=5.)
    def make_tower(self):
        names=['red','blue','green'];b=self.b
        pts=[v(-35,-53,0),v(36,-10,0),v(-25,54,0)]
        self.r.shuffle(pts)
        pts=[p+self.jitter(5) for p in pts]
        for i,(n,p)in enumerate(zip(names,pts)):
            frame(b,p+z(.055),30,30,1.8,.11,n);self.site("home_"+n,p)
            rest=pts[2]+z((2-i)*24.02) if self.ic=='tower' else p
            self.mount(n,'box',rest,(24,24,24),n,17)
    def make_bridge(self):
        b=self.b
        s=self.r.choice([-1,1])
        span=v(0,40*s,0)+self.jitter()
        depot=v(0,-63*s,0)+self.jitter()
        self.site("home_beam",depot,angular=7.)
        frame(b,depot+z(.06),100,26,1.8,.12,'ivory')
        for i,(n,dest)in enumerate(zip(('red','blue'),('west','east'))):
            p=span+v(30*(2*i-1),0,0)
            frame(b,p+z(.055),27,27,1.4,.11,n)
            self.site(dest,p,tol=4.)
            rest=p if self.ic!='loose' else v(42*(2*i-1),-12*s,0)+self.jitter()
            self.mount(n,'box',rest,(22,22,23),n,24)
        self.site("span",span+z(23.),tol=4.,support=('red','blue'),angular=5.)
        self.mount('beam','box',span+z(23.03) if self.ic=='built' else depot,(92,19,15),'ivory',26)
        f=self.w.find("body[@name='beam']")
        for x in (-30,30):box(f,(x,0,7.6),(3.,18.,.19),'ink',vis=True)
    def make_socket(self):
        b=self.b
        w=self.r.choice([-1,1]);side=self.r.choice([-1,1])
        at=v(w*34,43*side,0)+self.jitter();post=v(w*34,-43*side,0)+self.jitter()
        home_key=v(-w*37,43*side,0)+self.jitter()
        home_ring=v(-w*37,-43*side,0)+self.jitter()
        a=radians(self.r.choice([-1,1])*self.r.uniform(26,42))
        slack=(1.5,.75,.35)[self.level]
        self.site('home_tab',home_key,angular=5.)
        self.site('home_washer',home_ring);self.site('slit',at,a,tol=slack*1.5,angular=3.)
        self.site('post',post,tol=slack*1.25)
        frame(b,home_key+z(.045),41,20,1.5,.09,'teal')
        ring(b,home_ring+z(.048),18,16.5,.096,'gold')
        from .parts import draw
        wx,wy,_=draw(self,'tab',(34,14,22))
        frame(b,at+z(3.5),wx+2*slack,wy+2*slack,5,7,'steel',a,False)
        frame(b,at+z(7.06),wx+2+2*slack,wy+2+2*slack,1.4,.12,'ivory',a)
        cyl(b,post+z(12),7-slack,24,'steel',n='spindle')
        cyl(b,post+z(24.08),3,.16,'ink',vis=True)
        ring(b,post+z(.08),19,17,.16,'ivory')
        full=self.ic=='full'
        self.mount('tab','box',at if full else home_key,(34,14,22),'teal',21,a if full else 0.,2.)
        self.mount('washer','ring',post if full else home_ring,(26,26,16),'gold',24,grasp=1.,radius=7.)
    def make_route(self):
        b=self.b
        j=self.r.choice([-1,1]);k=self.r.choice([-1,1])
        pa=v(-37*j,-43*k,0)+self.jitter()
        if self.ic in ('corner','detour'):
            elbow=pa+v(0,86*k,0);gate=elbow+v(74*j,0,0)
            self.site('elbow',elbow,tol=7)
            ring(b,elbow+z(.06),16,14,.12,'fuse')
            dest=gate
            if self.ic=='detour':
                self.site('gate',gate,tol=7);ring(b,gate+z(.06),16,14,.12,'amber')
                dest=pa+v(74*j,0,0)
                box(b,(0,-20*k,8),(13,75,16),'steel')
                box(b,(0,-20*k,16.08),(6,73,.16),'red',vis=True)
        else:
            pa[0]=self.r.uniform(-25,25)
            dest=pa+v(0,99*k,0)
            if self.ic=='gate':
                p=pa+v(0,48*k,0)
                self.site('gate',p,tol=6)
                for u in (-1,1):
                    q=p+v(u*(22-2*self.level),0,0)
                    box(b,q+z(7),(10,21,14),'gold')
                    bolt(b,q+z(14.1))
        self.site("start",pa);self.site("finish",dest,tol=(9,6,4)[self.level])
        for p,c in ((pa,'ivory'),(dest,'green')):ring(b,p+z(.08),18,15,.16,c)
        puck=self.mount('puck','disk',pa,(22,22,14),'blue',31)
        g=puck.find('geom');g.set('priority','1');g.set('friction','.26 .00025 .00001' if not self.mech else '.38 .00025 .00001')
    def make_drawer(self):
        b=self.b
        side=self.r.choice([-1,1])
        org=v(32,-37*side,0)+self.jitter(1.5)
        for k in (-1,1):
            box(b,org+v(1,37*k,19),(78,5,38),'navy')
            box(b,org+v(-23,36*k,35),(2,5,6),'steel',vis=True)
        box(b,org+v(7,0,40),(66,79,4),'steel',n='case')
        frame(b,org+v(7,0,42.05),57,70,1,.1,'wire')
        for x in (-19,33):
            for y in (-32,32):bolt(b,org+v(x,y,42.08))
        box(b,org+v(38,0,18),(4,68,36),'wire')
        # A rail and backstop carry the drawer. The drawer has mass and friction.
        local=org+z(2.5)
        at=self.at(*local);s=body(self.w,'drawer',at,self.phi)
        add(s,'joint',name='drawer_rail',type='slide',axis='-1 0 0',range=(0,.058),damping=3,frictionloss=.22,solreflimit='.004 1')
        box(s,(0,0,0),(65,66,4),'warm',m=54*self.mass,n='bin_floor',mu=.81)
        frame(s,(0,0,8),59,60,3,13,'wire',vis=False)
        box(s,(-33,0,10),(4,66,22),'navy',m=12)
        box(s,(-42,0,13),(16,12,12),'steel',m=5)
        box(s,(-51,0,19),(12,16,22),'teal',m=7,n='grasp_handle')
        box(s,(-51,0,30.1),(4,11,.2),'ivory',vis=True)
        opened=self.ic in ('open','loaded')
        self.init['drawer_rail']=.058 if opened else 0.
        self.items['drawer']=Item('drawer','drawer',16,22,at,self.phi,0,q0=self.init['drawer_rail'],axis=v(-51,0,21))
        self.travel['drawer']={'open':.058,'shut':0.}
        home=v(-4,53*side,0)+self.jitter(6)
        self.site('home_fuse',home,tol=6)
        frame(b,home+z(.075),32,30,2,.15,'fuse')
        inside=local+z(2.)
        self.site('inside',inside,support=('drawer',),tol=12.)
        self.mount('fuse','box',inside+v(-58*opened,0,0) if self.ic in ('stored','loaded')else home,(23,20,18),'fuse',19,grasp=2.3)

    def make_console(self):
        b=self.b
        s=self.r.choice([-1,1]);swap=self.r.choice([-1,1])
        for n,sgn,col in [('start',swap,'green'),('stop',-swap,'red')]:
            p=v(37*sgn,60*s,0)+self.jitter()
            cyl(b,p+z(4),21,8,'ink')
            ring(b,p+z(8.2),19,16.8,.4,'steel')
            origin=self.at(*(p+z(17.5)))
            sb=body(self.w,n,origin,self.phi)
            add(sb,'joint',name=n+'_travel',type='slide',axis='0 0 -1',range=(0,.006),stiffness=245,
                damping=2,solreflimit='.004 1')
            cyl(sb,[0,0,0],14,6,col,m=11*self.mass,n=n+'_key')
            cyl(sb,[0,0,-3.65],8,1.3,'navy',m=1)
            if n=='start':ring(sb,z(3.08),7,5.6,.16,'ivory')
            else:box(sb,z(3.1),(9,9,.2),'ivory',vis=True)
            self.items[n]=Item(n,'press',28,6,origin,self.phi,0)
        p=v(35,-20*s,0)+self.jitter()
        cyl(b,p+z(2.5),32,5,'ink')
        ring(b,p+z(5.08),30,29,.16,'steel')
        for j in range(-6,7):
            a=radians(9*j)
            box(b,tf(p+z(5.12),a,(25.5,0,0)),(5.,.58,.24),'steel',a,vis=True)
        self.travel['dial']={'low':radians(-45),'zero':0.,'high':radians(45)}
        for k,col in zip(('low','zero','high'),('fuse','ivory','green')):
            a=self.travel['dial'][k]
            box(b,tf(p+z(5.16),a,(26.5,0,0)),(8.5,3.8,.32),col,a,vis=True)
        origin=self.at(*(p+z(14.5)))
        dial=body(self.w,'dial',origin,self.phi)
        add(dial,'joint',name='dial_shaft',type='hinge',axis='0 0 1',range=(-1.06,1.06),damping=.0015,
            frictionloss=.0022,armature=.000018)
        cyl(dial,(0,0,-6.5),20,5,'steel',m=25*self.mass)
        box(dial,(0,0,7),(34,14,22),'navy',m=15,n='dial_grip')
        box(dial,(9,0,18.09),(15,2.6,.18),'ivory',vis=True)
        bolt(dial,(0,0,18.06),1.7)
        self.init['dial_shaft']=radians(45) if self.ic in ('high','running') else 0.
        self.items['dial']=Item('dial','dial',14,22,origin,self.phi,9,q0=self.init['dial_shaft'])
        p=v(-41,-20*s,0)+self.jitter()
        box(b,p+z(3),(52,98,6),'ink')
        for i in (-1,1):
            box(b,p+v(i*16,0,7),(4,88,2),'wire')
            box(b,p+v(0,43*i,6.1),(23,3,.2),'red' if i<0 else 'green',vis=True)
        box(b,p+z(6.1),(5,80,.2),'black',vis=True)
        origin=self.at(*(p+z(18)))
        slide=body(self.w,'lock',origin,self.phi)
        add(slide,'joint',name='lock_rail',type='slide',axis='0 1 0',range=(-.029,.029),damping=2.2,frictionloss=.19,solreflimit='.003 1')
        box(slide,(0,0,-8),(22,18,5),'steel',m=14*self.mass)
        box(slide,(0,0,3),(20,15,17),'blue',m=18,n='lock_grip')
        for i in (-1,0,1):box(slide,(0,3*i,11.60),(13,.82,.2),'ivory',vis=True)
        self.init['lock_rail']=.029 if self.ic in ('armed','running') else -.029
        self.travel['lock']={'safe':-.029,'armed':.029}
        self.items['lock']=Item('lock','slider',15,17,origin,self.phi,5,q0=self.init['lock_rail'],axis=v(0,0,5))
    def model(self,visual=False,dt=.0005):
        root=X.fromstring(X.tostring(self.root))
        if not visual:
            for p in root.iter():
                for e in list(p):
                    if (e.tag=='mesh' and e.get('file')) or (e.tag=='geom' and e.get('group')=='2'):
                        p.remove(e)
        else:
            root.find('compiler').set('meshdir',model_path(DATA))
            vis=root.find('visual')
            add(vis,'global',offwidth=1024,offheight=768)
            add(vis,'quality',shadowsize=1024,offsamples=4,numslices=32,numstacks=16)
            add(vis,'map',znear=.002,zfar=4,shadowscale=.85)
            add(vis,'headlight',ambient='.44 .44 .44',diffuse='.22 .22 .22',specular='.12 .12 .12')
            b=root.find('worldbody')
            add(b,'light',name='soft',pos=(.08,.16,.82),dir=(.20,-.29,-1),type='directional',
                diffuse=(.43,.43,.43),specular=(.23,.23,.23),castshadow='false')
            add(b,'light',name='fill',pos=(.65,-.5,.5),dir=(-.4,.6,-1),type='directional',
                diffuse=(.13,.14,.15),specular=(.08,.08,.08),castshadow='false')
        m=mj.MjModel.from_xml_string(X.tostring(root,encoding='unicode'))
        m.opt.timestep=dt
        if m.nu!=self.actuators or m.neq or m.ntendon or m.ncam!=len(self.cameras):raise RuntimeError("invalid embodiment")
        for n,c in self.cameras.items(): assert m.body(m.camera(n).bodyid[0]).name==c['parent']
        return m
    def init_data(self,m):
        d=mj.MjData(m)
        for n,x in self.init.items():d.joint(n).qpos[0]=x
        return d
    def location(self,d,n):
        x=d.body(n)
        return x.xpos.copy()*1000,yaw(x.xmat.reshape(3,3))
    def dest(self,d,n):
        if n.startswith('top_'):
            base=n[4:];p,a=self.location(d,base)
            return Site(p+z(self.items[base].height/2),a,(5,4,2.5)[self.level],(base,))
        o=self.sites[n].copy()
        if n=='inside':
            p,a=self.location(d,'drawer');o.at=p+z(2.)
        return o
    def value(self,d,n):
        j={'cover':'cover_hinge','drawer':'drawer_rail','lock':'lock_rail','dial':'dial_shaft','start':'start_travel','stop':'stop_travel'}[n]
        return float(d.joint(j).qpos[0])
