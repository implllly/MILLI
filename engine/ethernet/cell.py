"""Independent assembly. The only scene-specific controllers are defined by the calling policy.
All geoms are SI, TCP assembly helpers and exported traces use mm.
"""
from .arms import *
from dataclasses import dataclass
from .spec import DEFAULT
import time
G=27.15
MASK=PLUG|BLADE|TAB|CORD|FINGER
ENV=MASK|FIX|NEAR|JACK|SPRING
@dataclass(frozen=True)
class Setup:
    k:str='ac'
    slot:int=5
    step_us:float=100.
    cord:int=0
    beta:float=12.
    flip:bool=True
    dx:float=-1.
    dz:float=-2.2
    strength:float=1.
    finger:float=1.
    cb:float=1.
    cx:float=364.
    cy:float=-34.
    length:float=129.
    lateral:float=12.
    z0:float=54.
    neighbors:bool=True
    pad:int=0
    angle:float=-50.
    reach:float=452.
    @property
    def A(self):return np.deg2rad(self.angle)
    @property
    def H(self):return H if self.angle==-50. else R.from_euler('z',self.A).as_matrix()
    @property
    def U(self):return self.H[:,0]
    @property
    def V(self):return self.H[:,1]
    def center(self):return np.array([self.cx,self.cy,68.])
    def origin(self):return self.center()-self.length*self.U+self.lateral*self.V+(self.z0-68)*Z
    def target(self):return self.center()+(self.slot-3)*S
    def offset(self):return np.array([self.dx-G,0,self.dz])
    def tcp(self,point):return point+self.H@self.offset()
    def start(self):return self.origin()+G*self.U
    def mast(self):
        # Configurable base-linked simulation mast fitted on the arm support.
        view={'l5':[77.,-144.,164.],'piper':[99.,-163.,172.],'panda':[15.,-129.,160.]}
        nominal=Setup(k=self.k)
        # Extrinsics must stay fixed to the base when the fixture moves.
        return view[self.k],(nominal.origin()+nominal.target())*.5+Z*10,35.5
def guard_robot(k,doc,spec):
    if k!='ac':
        for i,g in enumerate(doc.findall('.//worldbody//geom')):
            if g.get('class','').startswith(('collision','fingertip_pad_collision')):
                g.attrib.update(contype=str(FINGER|1024),conaffinity=str(JACK|PLUG|BLADE|TAB|CORD|FIX|NEAR|1024))
                if g.get('name')is None:g.set('name','robot_guard_%03d'%i)
def surroundings(a,c):
    A=c.A
    target=c.target();sleeve=body(a.w,'socket',target,(0,0,A));a.socket(sleeve)
    cage=body(a.w,'switch',c.center(),(0,0,A))
    def block(n,xyz,size,ct=FIX,p=cage):
        a.box(p,n,np.array(xyz)-np.array(size)*.5,np.array(xyz)+np.array(size)*.5,ct,MASK,.36)
    block('casing',[45,0,6],[58,24.45,100])
    block('top_cap',[8.8,0,48.3],[16.8,24.9,15.4])
    block('low_cap',[8.8,0,-42.7],[17.,24.9,2.6])
    block('wiring',[41.,0.,60.2],[16.6,13.,8.5])
    for sign in [-1,1]:
        block('front'+str(sign),[8.84,sign*10.13,-.12],[16.9,4.57,81.])
        block('trunk'+str(sign),[72.,sign*85,6.],[32.,24.,144.])
    block('rack',[91.,0,7.],[3.,243.,150.])
    block('clamps',[59,-31.,6.],[42,38.,52.])
    for j in range(1,6):
        if j==c.slot:continue
        h=(j-3)*16.25
        block('blank'+str(j),[7.5,0,h],[15.,16.2,16.2],NEAR)
    if c.neighbors:
        for slot in [2,4]:
            if c.slot==slot:raise ValueError('assigned port already connected')
            h=1 if slot==4 else -1;z=16.25*h
            block('neighbor'+str(slot),[-4.85,0,z],[10.,7.0,11.68],NEAR)
            block('neighbor_tab'+str(slot),[-1.95,-5.23,z],[4.2,3.32,3.37],NEAR)
            block('neighbor_boot'+str(slot),[-14.71,0,z],[10.71,10.42,12.52],NEAR)
            path=[(-33.,0.,0.),(-43.,0.,0.),(-52.,0.,0.),(-60.,0.,0.),(-76,6,1.5),(-91,30,1.4),(-96,65,-3),(-73,107,-6),(-40,118,-6),(10,108,-5),(43,75,-3),(70,68,-3),(70,74,-3)]
            if h<0:path=path[:4]+[(-78.,-7.,-12.),(-95.,-30.,-36.),(-100.,-66.,-46.),(-75.,-102.,-47.),(-40.,-118.,-47.),(3.,-113.,-45.),(35.,-94.,-40.),(51.,-67.,-25.),(62.,-62.,-15.),(70.,-75.,-13.)]
            path=np.array(path)+[12.65,0,z]
            for j,(p,q)in enumerate(zip(path,path[1:])):
                a.geom(cage,'jumper_%d_%d'%(slot,j),'capsule',NEAR,MASK,.42,fromto=mm([*p,*q]),size=mm([4.55 if j==0 else 3.07]))
    feed=body(a.w,'feed',c.origin(),(0,0,A))
    block('plinth',[-4,0,(-c.z0-26)*.5],[73,39,c.z0-26.],p=feed)
    for j,(x,z,b)in enumerate([(18.2,-5.84,3.46),((-24.6,-2.926,3.17) if c.cord else (-15.14,-3.28,3.47))]):
        block('seat_'+str(j),[x,0,(-26+z)*.5],[5.4 if j==0 or c.cord else 3.,12.68,26+z],p=feed)
        for side in (-1,1):
            block('cradle_%d_%d'%(j,side),[x,(b+1.56)*side,z+1.17],[5.4 if j==0 or c.cord else 3.,3.12,2.62],p=feed)
    a.box(a.w,'table',(-600,-750,-25),(1050,750,0),FIX,MASK,.45)

class Cell:
 def __init__(self,setup=Setup(),spec=DEFAULT,*,optics='reference'):
    c=self.c=setup;k=c.k
    if getattr(c,'side','R')=='L':
        from ac_compare.front import left_root
        doc,r,home=left_root(c)
    else:doc,r,home=make_root(k,c.step_us*1e-6,head=c.mast() if k!='ac'else None)
    if optics!='reference':
        from .panda_sensor import MOUNT,attach
        if k!='panda'or optics!=MOUNT:raise ValueError('unknown sensor assembly')
        attach(doc,r.wrist)
    guard_robot(k,doc,r)
    a=self.a=Structure(c.step_us,spec,doc,stiff=max(62.e-6,2.48e-6*c.step_us))
    surroundings(a,c)
    p=body(a.w,'plug',c.start()+.002*Z,(0,0,c.A))
    node(p,'freejoint',name='plug_free');a.plug(p)
    if c.cord:
        from .cord import tether
        tether(a,c,p)
    m=self.m=compile_root(doc)
    if optics!='reference':
        from .panda_sensor import verify
        verify(m)
    assert np.all(m.cam_bodyid>0)
    self.r=arm=Robot(k,m,r,home).orient(c.beta,c.flip)
    arm.att=c.H@rot(-c.beta)@rot(yaw=180*int(c.flip))@arm.fixed
    n=arm.n;assert m.nu==n+(2 if k=='ac' else 1)
    assert (m.jnt_qposadr[m.joint('contact0').id]==n+2)
    self.j=m.jnt_qposadr[m.joint('plug_free').id]
    self.il=self.j+7
    assert m.jnt_qposadr[m.joint('latch').id]==self.il
    assert all(j<n+2 for j in m.eq_obj1id)
    self.pin0=n+2
    self.idp=m.body('plug').id;self.idt=m.body('release_tab').id
    mask=np.isin(m.geom_contype,[JACK,PLUG,TAB,BLADE,SPRING])
    m.geom_solimp[mask,:3]=[.999,.99989,.000011]
    self.names=[m.geom(i).name for i in range(m.ngeom)]
    if k!='ac':
        kp=np.array([1350,1700,1250,360,235,160] if n==6 else [4500,4500,3500,3500,2000,2000,2000])
        kv=np.array([28,32,23,5.5,4.,2.5] if n==6 else [92,105,76,62,36,34,31])
        m.dof_frictionloss[:n]=0.
        m.actuator_gainprm[:n,0]=kp
        m.actuator_biasprm[:n,1]=-kp
        m.actuator_biasprm[:n,2]=-kv
        scale=.04/255 if k=='panda'else 1.
        m.actuator_gainprm[-1,0]=3200.*scale
        m.actuator_biasprm[-1,1]=-3200.
        m.actuator_biasprm[-1,2]=-32.
        m.eq_solref[:,0]=max(.00028,2.2*m.opt.timestep)
        m.eq_solimp[:,:3]=[.999,.9999,.000015]
        m.geom_friction[arm.pads,0]=1.05
    m.actuator_gainprm[:n,0]*=c.strength
    m.actuator_biasprm[:n,1]*=c.strength
    m.actuator_biasprm[:n,2]*=np.sqrt(c.strength)
    m.actuator_gainprm[n:,0]*=c.finger
    m.actuator_biasprm[n:,1]*=c.finger
    m.actuator_biasprm[n:,2]*=np.sqrt(c.finger)
    m.geom_solref[arm.pads,0]=max(.00045,2.6*m.opt.timestep)
    m.geom_solimp[arm.pads,:3]=[.998,.9995,.000030]
    if c.pad:
        tau,imp=[None,(.00182,.975),(.003,.934),(.00125,.96),(.00152,.99),(.00148,.979),(.00210,.981),(.00134,.965)][c.pad]
        m.geom_solref[arm.pads,0]=tau
        m.geom_solimp[arm.pads,:3]=[imp,.997,.00011]
        if c.pad>=5:
            # The elastomer contact is the softer material, independent of the microwire and spring solver.
            m.geom_priority[arm.pads]=1
            m.geom_solref[arm.pads,1]=1.5 if c.pad in (5,6) else 1.
            m.geom_solimp[arm.pads,:3]=[imp,.996,.0001]
    m.geom_condim[arm.pads]=4
    m.geom_friction[arm.pads,1]=.0013
    self.d=mj.MjData(m)
 def pose(self):
    d=self.d;H=self.c.H
    return np.r_[H.T@(d.qpos[self.j:self.j+3]*1000.-self.c.target()),R.from_matrix(H.T@R.from_quat(np.roll(d.qpos[self.j+3:self.j+7],-1)).as_matrix()).as_rotvec(degrees=True)]
 def contacts(self):
    d=self.d
    return {self.names[i]+'/'+self.names[j]:round(-a*1.e6,1)for (i,j),a in zip(d.contact.geom,d.contact.dist)}
 def reset(self,height=25,gap=24,q0=None):
    m,d,r,c=self.m,self.d,self.r,self.c
    mj.mj_resetData(m,d)
    p=c.tcp(c.start())+Z*height
    if q0 is None and hasattr(c,'workpose_q'):q0=c.workpose_q(p)
    if q0 is None:
        err,q,margin=r.seedq(p,5)
        if err>1.e-5:raise ValueError(('IK',err,q,margin))
    else:q=q0
    d.qpos[:r.n+2]=r.joints(q,gap)
    r.command(d,q,gap)
    mj.mj_forward(m,d)
    return q
if __name__=='__main__':
    for k in ARMS:
        a=Cell(Setup(k))
        q=a.reset()
        print(k,a.m.ngeom,len(a.r.pads),a.m.nv,a.contacts(),np.round(q,2),a.r.xyz(a.d),flush=True)
        t=time.time();mj.mj_step(a.m,a.d,1000)
        print(round(time.time()-t,3),a.contacts(),a.pose().round(3),flush=True)
