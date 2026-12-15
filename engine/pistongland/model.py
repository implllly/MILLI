"""Contact model and validation mandrel. MJCF in SI and generated profiles in mm."""
from .compound import *
from xml.etree import ElementTree as ET
from time import perf_counter
def attr(a):
    if isinstance(a,(tuple,list,np.ndarray)):return ' '.join(attr(i)for i in a)
    return str(a)
def create(p,tag,**kw):return ET.SubElement(p,tag,{k:attr(v)for k,v in kw.items()})
def mm(x):return np.asarray(x)*.001
def turn(phi):return [math.cos(phi*.5),0.,0.,math.sin(phi*.5)]
RUB,GUIDE,TOP,ROOT,BASE,FEED,PADP,PADM,PETAL,PRESS,MOUNT,FRAME,LEFT,RIGHT,TABLE=[1<<i for i in range(15)]
JAW=PADP|PADM
HUB=GUIDE|TOP|ROOT|BASE
ARM=LEFT|RIGHT
@dataclass(frozen=True)
class Form(Rubber):
    step:float=10.
    gravity:float=9.81
    tau:float=109.
    damper:float=1.
    compliance:float=.78
    friction:float=.11
    friction_ring:float=.63
    islands:bool=True
    angle:float=0.
    segments:int=112
    gridgap:float=.024
    smart:bool=True
    @property
    def dt(self):return self.step*1.e-6
    def guard(self):
        super().guard()
        assert 1.<=self.step<=25. and 2.*self.step<=self.tau
        assert 0.<self.compliance<.99 and 0.<self.friction<=1.3
        assert 48<=self.segments<=280 and 0<=self.angle<=360.
class Die:
    def __init__(self,c,root=None):
        c.guard();self.c=c
        if root is None:
            root=ET.Element('mujoco',model='NBR ring fixture')
            create(root,'compiler',angle='radian',inertiafromgeom='auto')
            create(root,'option')
            create(root,'worldbody')
        self.root=root;self.w=root.find('worldbody')
        if root.find('asset')is None:create(root,'asset')
        self.assets=root.find('asset')
        if root.find('contact')is None:create(root,'contact')
        self.ex=root.find('contact')
        opt=root.find('option')
        if not c.islands:
            flags=opt.find('flag')
            if flags is None:flags=create(opt,'flag')
            flags.set('island','disable')
        opt.attrib.update(timestep=attr(c.dt),integrator='implicitfast',solver='Newton',iterations='35',tolerance='1e-10',
                          gravity=attr([0.,0.,-c.gravity]),cone='elliptic',jacobian='sparse',impratio='4')
    def geom(self,p,name,ty,cat,mask,mu=None,**kw):
        c=self.c
        if mu is None:mu=c.friction
        return create(p,'geom',name=name,type=ty,contype=cat,conaffinity=mask,condim=3,priority=(1 if cat==RUB else 2),
               friction=[mu,.00023,.000019],solref=[c.tau*1.e-6,c.damper],
               solimp=[c.compliance,.985,.000169,.5,2],**kw)
    def ring(self,pos):
        c=self.c
        n=c.n;length=c.reach*c.chord
        iz=c.mass/n*(3.*c.r0**2+c.arc**2)/12.*1.e-6
        iy=c.mass/n*(.5*c.r0*c.r0)*1.e-6
        for i,r in enumerate(c.rest(phase=math.radians(c.angle))):
            part=create(self.w,'body',name='rub'+str(i),pos=mm(pos)+r[:3],quat=r[3:])
            create(part,'freejoint',name='rub'+str(i))
            create(part,'inertial',mass=c.mass/c.n,pos='0 0 0',diaginertia=[iz,iy,iz])
            self.geom(part,'cord'+str(i),'capsule',RUB,RUB|HUB|FEED|JAW|PETAL|PRESS|MOUNT|FRAME|ARM|TABLE,c.friction_ring,
                      fromto=mm([0.,-.5*length,0.,0.,.5*length,0.]),size=1.25*c.r0*.001)
            # Overlapping skins of neighbouring elements are part of one material section.
            for j in range(1,1+math.ceil((c.diameter+length)/c.chord)):
                create(self.ex,'exclude',body1='rub'+str(i),body2='rub'+str((i+j)%n))
    def shaft(self,p,label,profile,cat,mu=None):
        # Convex lathed pieces. Top and bottom lands are separated by the reduced-diameter root.
        c=self.c;t=c.segments
        phi=math.tau*np.arange(t)/t
        xyz=np.vstack([np.c_[r*np.cos(phi),r*np.sin(phi),np.full(t,z)]for z,r in profile])
        mesh=label+'mesh'
        create(self.assets,'mesh',name=mesh,vertex=mm(xyz).ravel(),inertia='convex')
        self.geom(p,label,'mesh',cat,RUB|JAW|PETAL|PRESS|MOUNT|ARM,mu,mesh=mesh)
    def cylinder(self,p,n,cat,r,lo,hi,mu=None):
        return self.geom(p,n,'cylinder',cat,RUB|JAW|PETAL|PRESS|MOUNT|ARM,mu,pos=mm([0.,0.,.5*(lo+hi)]),size=mm([r,.5*(hi-lo)]))
class Meter:
    width=96
    def __init__(self,x,P):
        c=self.c=x.c;m=self.m=x.m;n=c.n
        self.par=c.params;self.P=mm(P)
        self.q=m.joint('rub0').qposadr[0];self.v=m.joint('rub0').dofadr[0]
        self.g=m.geom('cord0').id
        self.index=np.array([c.n,m.body('rub0').id,self.g,self.q,self.v,
                 -1 if mj.mj_name2id(m,mj.mjtObj.mjOBJ_JOINT,'spring0')<0 else m.joint('spring0').qposadr[0]],np.int32)
        self.tag=np.zeros(m.ngeom,np.int32)
        for i in range(m.ngeom):
            k=m.geom(i).name
            if k.startswith('nose'):self.tag[i]=int(k[4:])+1
        self.dll=OUT/'material.so'
        self.fn=ct.CDLL(str(self.dll.resolve())).simulate
        self.fn.argtypes=[ct.c_void_p]*6+[ct.c_int]*2+[ct.c_void_p];self.fn.restype=ct.c_int
        assert m.nv==self.v+6*n and m.nq==self.q+7*n
        assert [m.geom('cord'+str(i)).id for i in range(n)]==list(range(self.g,self.g+n))
        assert np.all(m.body_gravcomp[self.index[1]:self.index[1]+n]==0.)
        self.ceiling=m.geom_aabb[self.g:self.g+n].copy()
    def prepare(self,d):
        # Maintain a conservative static BVH. Radius changes are bounded by the undeformed compilation envelope.
        xyz=d.qpos[self.q:].reshape(-1,7)[:,:3]
        edge=np.linalg.norm(np.roll(xyz,-1,axis=0)-xyz,axis=1)/(.001*self.c.chord)
        r=self.c.r0*.001*(1.+self.c.contraction*(1./np.sqrt(.5*(edge+np.roll(edge,1)))-1.))
        assert np.all(r>0.)and np.max(r)<=self.c.r0*.001*1.25
        self.m.geom_size[self.g:self.g+self.c.n,0]=r
        mj.mj_forward(self.m,d)
    def advance(self,d,z):
        assert z.shape==(len(z),self.width)and len(z)>0 and z.dtype==np.float64 and z.flags['C_CONTIGUOUS'] and z.flags['WRITEABLE']
        assert not d.qfrc_applied.any()and not d.xfrc_applied.any()
        ret=self.fn(self.m._address,d._address,self.par.ctypes.data,self.index.ctypes.data,self.tag.ctypes.data,
               self.P.ctypes.data,len(z),self.width,z.ctypes.data)
        if ret or d.warning.number.sum():raise ArithmeticError(('ring force update',ret,d.time,d.warning.number))
        assert not d.qfrc_applied.any()
class Unit:
    def boot(self,die,center):
        self.c=die.c
        self.xml=ET.tostring(die.root,encoding='unicode')
        self.m=m=mj.MjModel.from_xml_string(self.xml);self.d=d=mj.MjData(m)
        self.meter=Meter(self,center)
        self.meter.prepare(d)
        assert m.neq==0
def coupon(c,style,stretch):
    die=Die(c)
    p=create(die.w,'body',name='reference')
    if style=='floor':die.cylinder(p,'seat',BASE,31.,-2.8,-c.r0-.005)
    elif style=='gauge':
        die.cylinder(p,'root',ROOT,12.9,-7.,7.)
    elif style!='free':raise ValueError(style)
    die.ring([0.,0.,0.])
    a=Unit();a.boot(die,[0.,0.,0.])
    d=a.d;d.qpos[:]=c.rest(stretch=stretch,phase=math.radians(c.angle)).ravel()
    a.meter.prepare(d)
    return a
def run(ident,style='gauge',stretch=1.055,duration=32,**kw):
    c=Form(**kw)
    if style!='floor':c=replace(c,gravity=0.)
    a=coupon(c,style,stretch);s=perf_counter();raw=np.empty((round(.001*duration/c.dt),96))
    a.meter.advance(a.d,raw)
    elapsed=perf_counter()-s
    assert np.isfinite(raw).all()
    print(ident,'n',c.n,'wall',round(elapsed,3),'elapsed',round(a.d.time,6),'steps',len(raw),
          'peak',raw[:,[6,7,11,12,13,24,27,30,38,40,41,83,84]].max(0).round(7),flush=True)
    print('final',np.mean(raw[-500:,[6,7,11,12,13,24,27,30,38,40,41,83,84]],axis=0).round(8),'energy',raw[-1,1:5],flush=True)
    folder=OUT/'coupons';folder.mkdir(exist_ok=True)
    with (folder/(ident+'.npz')).open('xb')as g:
        np.savez_compressed(g,setup=json.dumps(dict(design=asdict(c),style=style,initial=stretch)),time=elapsed,
                 raw=raw,last=a.d.qpos,vel=a.d.qvel,code=sha(__file__),runner=sha(a.meter.dll))
if __name__=='__main__':run(sys.argv[1],**(json.loads(sys.argv[2])if len(sys.argv)>2 else{}))
