"""AC-One dual-arm FFC fit check. No world-space servos, no actuator on connector or cable."""
from .fixture import *
from usbbay.station import robot,solve,parked,ROBOT
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace
import sys,time,json
OUT=Path('experiments/flexlock/dual')
@dataclass(frozen=True)
class Design(Spec):
    root:float=-20.
    angle:float=-76.
    X:float=388.
    Y:float=-8.
    Z:float=51.
    spread:float=66.
    back:float=64.
    side:float=0.
    other:float=0.
    hl:float=28.
    hr:float=29.
    table:float=.472
    mu:float=.86
    rubber:float=.000123
    impedance:float=.953
    radius:float=.194
    shank:float=.89
    saddle:bool=False
    pad_gap:float=5.34
    @property
    def at(self):return np.array([self.X,self.Y,self.Z])
    @property
    def R(self):return Rotation.from_euler('z',self.angle,degrees=True).as_matrix()
    @property
    def source(self):return np.array([self.root,self.bias,self.table+self.thickness/2+.013])
    def world(self,u):return self.at+self.R@u
    def left(self,f,gap):
        return solve(self.world(np.array(f)+[-self.grip-self.spread,self.side,self.hl]),'L',rad(self.angle),gap)
    def right(self,f):
        return solve(self.world(np.array(f)+[self.back,self.other,self.hr]),'R',rad(self.angle)+np.pi,22.)
    def start(self):return self.source+[0.,0.,8.5],12.,np.array([-3.75,0.,8.5])
def mounts(a):
    c=a.c;doc=a.root
    for geom in doc.findall('.//worldbody//geom'):
        if geom.get('contype')!=str(ROBOT):continue
        name=(geom.get('name')or'')+' '+(geom.get('mesh')or'')
        left='left'in name.lower()
        geom.set('contype',str(NEAR if left else 2*NEAR))
        geom.set('conaffinity',str(ENV|CABLE|((2*NEAR)|TOOL if left else NEAR|FINGER)))
    # precision extensions, attached to original finger bodies
    for i,n in enumerate(('left_link7','left_link8')):
        s=1-2*i
        b=doc.find(".//body[@name='%s']"%n)
        link=node(b,'body',name='tweezer%d'%i,pos=mm([69.+c.hl,-s*25.424-c.side,6.2702+c.spread+i*.0001]),
                  quat=(.7071067811865476,0.,-.7071067811865476,0.),gravcomp='1')
        inertia(link,.0089,[-c.spread*.47,c.side*.5+s*1.39,c.hl*.717],math.hypot(c.spread,c.side),3.43,c.hl*.884)
        mask=TOOL|ENV|CABLE|2*NEAR
        def slab(n,lo,hi):
            return a.box(link,n+str(i),lo,hi,FINGER,mask,.36)
        x=-c.spread;h=c.hl
        slab('clip',[x-4.,c.side+s*.75,h-8.5],[x+4.,c.side+s*3.63,h+(2.48 if c.saddle else -.61)])
        if c.side:
            a.geom(link,'rail%d'%i,'box',FINGER,mask,.36,pos=mm([x*.5,c.side*.5+s*1.82,h-5.26]),
                   size=mm([math.hypot(c.side,x)*.5+.74,1.13,3.14]),euler=[0.,0.,math.atan2(-c.side,-x)])
        else:slab('rail',[x+.01,s*.77,h-8.4],[1.87,s*3.27,h-2.12])
        slab('stalk',[-1.82,s*.64,.60],[1.82,s*2.96,h-8.4])
        slab('nose',[-1.46,s*.46,-.356],[1.46,s*2.96,.60])
        g=a.box(link,'pad%d'%i,[-1.46,0.,-.356],[1.46,s*.46,.515],FINGER,mask,c.mu)
        g.attrib.update(solref='%g 1'%c.rubber,priority='1',solimp='%g .9996 .000018 .5 2'%c.impedance,
                         condim='4',friction=f'{c.mu:.7f} .00015 .000001')
        node(link,'site',name='line%d'%i,pos=(0.,0.,0.),size=.00012)
    # Load-bearing frame flanks the lever. The broad edge is the only intended contact.
    b=doc.find(".//body[@name='right_link16']")
    tool=node(b,'body',name='spatula',pos=mm([152.97+c.hr,1.786+c.other,c.back]),quat=(0.,.7071067811865476,0.,-.7071067811865476),gravcomp='1')
    inertia(tool,.0248 if c.saddle else .021,[c.back*.61,c.other*.5,c.hr+(18. if c.saddle else 11.)],math.hypot(c.back,c.other),11.,99. if c.saddle else 69.)
    mask=ENV|CABLE|FINGER|NEAR
    def box(n,l,h):a.box(tool,n,l,h,TOOL,mask,.3)
    box('socket_handle',[c.back-4.1,c.other-4.,c.hr-5.5],[c.back+4.1,c.other+4.,c.hr+(84.3 if c.saddle else 54.)])
    if c.other:
        a.geom(tool,'spine','box',TOOL,mask,.30,pos=mm([c.back*.5,c.other*.5,c.hr-8.25]),
               size=mm([.5*math.hypot(c.back,c.other)+.85,3.65,2.75]),euler=[0.,0.,math.atan2(c.other,c.back)])
        box('brace',[-1.5,-6.69,c.hr-11.],[1.5,6.69,c.hr-5.5])
    else:box('spine',[-1.25,-6.69,c.hr-11.],[c.back,6.69,c.hr-5.5])
    for i,h in enumerate([-1,1]):
        box('bracket%d'%i,[-1.15,h*5.68,3.8],[1.15,h*6.64,c.hr-11.])
        box('stem%d'%i,[-c.shank*.5,h*5.68,.28],[c.shank*.5,h*6.37,3.8])
        a.geom(tool,'bottom%d'%i,'capsule',TOOL,mask,.24,fromto=mm([0,h*6.025,.01,0,h*6.025,.51]),size=mm([.265]))
    a.geom(tool,'axle','capsule',TOOL,mask,.24,fromto=mm([0,-6.025,0.,0,6.025,0.]),size=mm([.086]))
    a.geom(tool,'edge','capsule',TOOL,mask,.24,fromto=mm([0,-2.55,0,0,2.55,0]),size=mm([c.radius]))
    node(tool,'site',name='blade_center',size=.00012,pos=(0.,0.,0.))
def bed(a,p):
    c=a.c
    def box(n,l,h):a.box(p,n,l,h,BASE,CABLE|FINGER|TOOL|NEAR|2*NEAR,.33)
    box('pallet',[-91.,-42.,2.-c.Z],[54.,42.,10.-c.Z])
    for i,x in enumerate((.12,30.)):
        for j,y in enumerate((-19.6,19.6)):
            a.geom(p,'stand%d%d'%(i,j),'cylinder',BASE,CABLE|FINGER|TOOL|NEAR|2*NEAR,.3,
                   pos=mm([x,y,(8.4-c.Z)*.5]),size=mm([2.86,(c.Z-11.6)*.5]))
            a.geom(p,'screw%d%d'%(i,j),'cylinder',BASE,CABLE|FINGER|TOOL|NEAR|2*NEAR,.3,
                   pos=mm([x,y,.811]),size=mm([2.32,.811]))
    # Controller board and components are work-cell obstacles.
    box('driver',[12.,-4.75,0.],[21.5,4.75,1.26])
    box('port',[27.,-11.8,0.],[36.7,-2.2,3.45])
    box('header',[10.2,13.,0.],[25.44,18.08,8.18])
    for j in range(4):
        y=-10.+j*2.3;box('bypass%d'%j,[6.2,y-.36,.0],[7.96,y+.36,.83])
    s=c.table;xa=c.root-c.grip
    box('feeding',[-83.,-14.,10.-c.Z],[c.root+3.26,14.,s-4.])
    box('deck',[-83.,-8.,s-4.],[xa-3.14,8.,s])
    box('ledge',[xa-3.14,-2.6,s-4.],[xa+3.14,2.6,s])
    box('lip',[xa+3.14,-8.,s-4.],[c.root-max(c.exposed+.14,3.91),8.,s])
    for i,y in enumerate([-1,1]):
        box('fence%d'%i,[c.root-5.48,3.493*y,s],[c.root-4.25,5.94*y,s+.71])
    a.box(a.w,'vinyl',[112.,-438.5,0.],[696.,438.5,2.],BASE,NEAR|2*NEAR|CABLE|TOOL|FINGER,.45)
    a.box(a.w,'desk',[-94.,-676.,-25.],[891.,710.,0.],BASE,NEAR|2*NEAR|CABLE|TOOL|FINGER,.39)
class Cell:
 def __init__(self,c=Design()):
    self.c=c;self.R=c.R
    r=robot();a=Fixture(c,root=r);mounts(a)
    p=body(a.w,'dock',c.at,[0.,0.,rad(c.angle)])
    a.connector(p);bed(a,p)
    a.ribbon(a.w,c.world(c.source),Rotation.from_matrix(c.R))
    self.xml=xml.tostring(r,encoding='unicode')
    self.m=m=a.compile()
    self.d=mj.MjData(m)
    self.names=[m.geom(i).name for i in range(m.ngeom)]
    assert m.nu==16 and m.neq==0 and np.all(m.cam_bodyid>0)and np.all(m.actuator_trnid[:,0]==np.arange(16))
    assert not m.body_gravcomp[m.body('ribbon').id]
    self.index=m.joint('freeFFC').qposadr[0]
    self.reset()
 def reset(self):
    c=self.c;d=self.d;m=self.m;mj.mj_resetData(m,d)
    l,g,r=c.start();self.setpair(l,g,r)
 def setpair(self,l,g,r):
    c=self.c;d=self.d;m=self.m
    ctrl=np.r_[c.left(l,g),c.right(r)]
    d.qpos[:16]=ctrl;d.ctrl[:]=ctrl
    assert np.all(ctrl>=m.actuator_ctrlrange[:,0])and np.all(ctrl<=m.actuator_ctrlrange[:,1])
    mj.mj_forward(m,d)
 def tools(self):
    d=self.d;c=self.c
    a,b,v=[self.R.T@(1000*d.site(n).xpos-c.at)for n in('line0','line1','blade_center')]
    return .5*(a+b)+[c.grip,0.,0.],a[1]-b[1],v
 def pose(self):
    s=self.d.qpos[self.index:self.index+7]
    R=self.R.T@Rotation.from_quat(np.roll(s[3:],-1)).as_matrix()
    return self.R.T@(1.e3*s[:3]-self.c.at),R
 def collisions(self):
    return {self.names[i]+'/'+self.names[j]:round(-a*1.e6,1)for (i,j),a in zip(self.d.contact.geom,self.d.contact.dist)}
if __name__=='__main__':
    t=time.monotonic();c=Design(**(json.loads(sys.argv[1])if len(sys.argv)>1 else {}))
    s=Cell(c);m=s.m;d=s.d
    print('build',round(time.monotonic()-t,3),m.nu,m.nq,m.ngeom,m.ncam,s.collisions(),s.tools(),flush=True)
    for g in (8.,6.50):
        s.setpair(c.source,g,[-.57,0.,.54])
        print('source',s.tools(),s.collisions())
        s.setpair([1.95,0.,.738],g,[-.49,0.,2.2])
        print('seat',s.tools(),s.collisions())
    s.reset();t=time.monotonic();mj.mj_step(m,d,nstep=2000)
    print('warm',round(time.monotonic()-t,4),s.tools(),s.pose()[0],s.collisions(),flush=True)
