"""AC-One dual arm carrier. USB-C coupon at the edge of a mounted PCB. Human units mm.
Two articulated arms, dynamic plug, two jaw contacts, no fixture constraint on the plug.
"""
from model_paths import model_path
from .bimanual import DATA,cams,parked,solve,offset,H,P,C,A,dual
from .components import Build,Model,body,node,xml,mm,MALE,INSERT,LATCH,LEAF,GROUND,BOARD,OTHER,ROBOT,WIRE,OUTER,PLASTIC,np,mj,dataclass,time,sys,replace
from scipy.spatial.transform import Rotation as Rot
from scipy.interpolate import PchipInterpolator
from . import typec
from pathlib import Path
SHELL_CONTACT=MALE|INSERT|LATCH|LEAF|GROUND
AMBIENT=BOARD|OTHER
def robot():
    x=xml.parse(DATA/'dual.xml').getroot()
    x.find('compiler').set('meshdir',model_path(DATA.resolve()))
    for g in x.findall('.//worldbody//geom'):
        if g.get('group')=='3':
            g.attrib.update(contype=str(ROBOT),conaffinity=str(SHELL_CONTACT|AMBIENT|WIRE|OUTER|PLASTIC))
    for u in x.findall('.//worldbody//body'):
        k=u.get('name')
        if k.startswith(('right_link','left_link')) and k not in ('right_link17','right_link18','left_link7','left_link8'):
            node(u,'geom',name='guard_'+k,type='mesh',mesh=k,mass=0,contype=ROBOT,conaffinity=AMBIENT|WIRE|OUTER|SHELL_CONTACT,group=3,rgba='0 0 0 0')
    return x
def fixtures(a,span=-104.,bias=16.):
    def box(p,n,pos,dim):
        a.box(p,n,np.array(pos)-np.array(dim)*.5,np.array(pos)+np.array(dim)*.5,BOARD,ROBOT|SHELL_CONTACT|WIRE,.54)
    t=body(a.w,'target',C,(0,0,A));typec.receptacle(a,t)
    box(t,'board',(40.55,0,-2.53),(78,64,1.6))
    box(t,'cpu',(38,0,-1.01),(10.,10.,1.44))
    box(t,'header',(70.27,0,2.39),(5.08,25.4,8.24))
    box(t,'alloy',(47,0,-41.95),(110,111,8.1))
    box(t,'pallet',(41,0,-33.115),(90,86,9.57))
    for i,(x,y)in enumerate([(11,-26),(55,13),(61,-13),(55,-24)]):
        a.geom(t,'cap%d'%i,'cylinder',BOARD,ROBOT|SHELL_CONTACT|WIRE,.44,pos=mm([x,y,1.19]),size=mm([2.74,2.92]))
    for j in (-1,1):
        for x in (6,75):
            a.geom(t,'post%d%d'%(x,j),'cylinder',BOARD,ROBOT|SHELL_CONTACT|WIRE,.48,pos=mm([x,j*27.4,-14.05]),size=mm([3.12,14.25]))
        box(t,'support%d'%j,(37,j*30.34,-15.83),(43,3.,25.))
        box(t,'sideclamp%d'%j,(58,j*36.36,-13.35),(9,7.75,29.96))
        box(t,'hold%d'%j,(58,j*34,.48),(6.,11.9,4.42))
    f=body(a.w,'feed',offset(span,bias,0),(0,0,A))
    box(f,'baseplate',(-16,0,-42.45),(63,53,7.1))
    box(f,'riser',(-16,0,-24.7),(40,27,28.4))
    box(f,'locator',(-13.975,0,-7.),(14.4,8,7.))
    for h in (-1,1):box(f,'boot_rail%d'%h,(-24,h*4.13,-5.05),(5.,2.1,10.9))
    box(a.w,'vinyl',(404,0,1.),(584,877,2.))
    box(a.w,'desk',(398.5,17.,-12.5),(985.,1386.,25.))
def attach(a,plug,n=14,factor=1,boot=0.):
    # 4.10 mm cable. Free tail rests on the antistatic worktop.
    pts=np.array([[-27.,0,0],[-45,0,0],[-67,1,-4],[-86,5,-16],[-113,17,-39],
            [-130,32,-43.92],[-136,74,-43.92],[-113,118,-43.92],[-35,155,-43.92],[35,173,-43.92],
            [73,204,-43.92],[88,251,-43.92]])
    pts[:,0]+=boot
    t=np.r_[0,np.linalg.norm(np.diff(pts,axis=0),axis=1).cumsum()]
    u=np.r_[0,t[1],np.linspace(t[1],t[-1],n)[1:]];v=PchipInterpolator(t,pts)(u)
    p=plug;last=np.eye(3);place=mm(v[0])
    for i,(s,e)in enumerate(zip(v,v[1:])):
        L=np.linalg.norm(e-s);x=(s-e)/L
        y=np.cross([0.,0.,1.],x);y/=np.linalg.norm(y)
        m=np.c_[x,y,np.cross(x,y)]
        ob=node(p,'body',name='usbcord%d'%i,pos=place,quat=np.roll(Rot.from_matrix(last.T@m).as_quat(),1))
        ell=L*.001;mass=ell*.019;J=mass*(ell**2/12+.00205**2/4)
        node(ob,'inertial',pos=mm([-L*.5,0,0]),mass=mass,diaginertia=(mass*(.00205**2)/2,J,J))
        node(ob,'joint',name='flex%d'%i,type='ball',damping=.000033*factor,stiffness=.000068*factor/ell,armature=1.7e-8,limited='true',range=(0.,1.26),solreflimit=(.0008,1.))
        a.geom(ob,'cable%d'%i,'capsule',WIRE,AMBIENT|ROBOT|WIRE|OUTER|MALE,.34,fromto=mm([0,0,0,-L,0,0]),size=mm([2.05]),solmix=.33)
        p=ob;last=m;place=mm([-L,0,0])
    node(ob,'site',name='tail',pos=place,size=.0001)
    return v
@dataclass(frozen=True)
class Design:
    hand:str='L'
    flip:int=-1
    step_us:float=25.
    cord:int=16
    factor:float=1.
    span:float=-104.
    bias:float=16.
    grab:float=14.
    dz:float=-1.5
    finger:float=1.
    arm:float=1.
    padtau:float=.00065
    padimp:float=.998
    damping:float=1.
    friction:float=1.10
    latch:float=16.
    def source(self):return np.array([self.span,self.bias,0.])
    def theta(self):return A+np.pi*(int(self.hand=='R') if self.flip<0 else self.flip)
    def tcp(self,xyz):return offset(*(np.array(xyz)+[-self.grab,0,self.dz]))
    def joints(self,xyz,gap):return solve(self.tcp(xyz),self.hand,self.theta(),gap)
class Bay:
 def __init__(self,c=Design()):
    self.c=c
    doc=robot();a=Model(Build(step_us=c.step_us,continuous=True,latch_n_mm=c.latch,impedance=.959,tau_us=max(2.48*c.step_us,34.)),root=doc)
    fixtures(a,c.span,c.bias)
    p=body(a.w,'plug',offset(c.span,c.bias,.006),(0,0,A))
    node(p,'freejoint',name='plug_free');typec.plug(a,p)
    if c.cord:self.rope=attach(a,p,c.cord,c.factor)
    self.compile(doc)
 def compile(self,doc):
    c=self.c
    self.m=m=mj.MjModel.from_xml_string(xml.tostring(doc,encoding='unicode'))
    self.d=mj.MjData(m)
    assert m.nu==16 and m.neq==0 and np.all(m.cam_bodyid>0)
    assert list(m.actuator_trnid[:,0])==list(range(16))
    self.a=i=0 if c.hand=='L'else 8
    self.active=slice(i,i+8);self.idle=slice(8-i,16-i);self.tip='left_tcp' if not i else 'right_tcp'
    self.j=m.joint('plug_free').qposadr.item()
    self.names=[m.geom(j).name for j in range(m.ngeom)]
    pad=m.geom_contype==ROBOT
    m.geom_solref[pad]=[c.padtau,c.damping]
    m.geom_solimp[pad,:3]=[c.padimp,.9995,.00003]
    m.geom_friction[pad,0]=c.friction
    m.geom_friction[pad,1]=.0013;m.geom_condim[pad]=4
    for r,strength in [(slice(i,i+6),c.arm),(slice(i+6,i+8),c.finger)]:
        m.actuator_gainprm[r,0]*=strength;m.actuator_biasprm[r,1]*=strength;m.actuator_biasprm[r,2]*=np.sqrt(strength)
    self.reset()
 def reset(self,above=19,gap=27):
    d=self.d;m=self.m;c=self.c
    mj.mj_resetData(m,d)
    d.qpos[self.idle]=parked('R'if self.a==0 else'L')
    first=c.approach(above) if hasattr(c,'approach') else c.source()+[0,0,above]
    d.qpos[self.active]=c.joints(first,gap)
    d.ctrl[:]=d.qpos[:16]
    assert np.all(d.ctrl>=m.actuator_ctrlrange[:,0]) and np.all(d.ctrl<=m.actuator_ctrlrange[:,1])
    mj.mj_forward(m,d)
 def tip_pose(self):return H.T@(self.d.site(self.tip).xpos*1000-C)+[self.c.grab,0,-self.c.dz]
 def pose(self):
    q=self.d.qpos[self.j:self.j+7]
    return np.r_[H.T@(q[:3]*1000-C),Rot.from_matrix(H.T@Rot.from_quat(np.roll(q[3:],-1)).as_matrix()).as_rotvec(degrees=True)]
 def cable(self):
    if not self.c.cord:return []
    return np.array([self.d.body('usbcord%d'%k).xpos.copy()for k in range(self.c.cord)]+[self.d.site('tail').xpos.copy()])*1000.
 def contacts(self):
    d=self.d
    return {self.names[i]+'/'+self.names[j]:round(-a*1.e6,1)for (i,j),a in zip(d.contact.geom,d.contact.dist)}
if __name__=='__main__':
 m=Bay();print(m.m.ngeom,m.m.nq,m.j,m.tip_pose(),m.pose(),m.contacts())
 print(m.cable().round(2))
 mj.mj_step(m.m,m.d,nstep=4000)
 print(m.pose(),m.tip_pose(),m.contacts(),m.d.warning.number)
