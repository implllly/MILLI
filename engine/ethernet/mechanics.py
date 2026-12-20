"""Micromechanical coupon and plug, unilateral contacts via MuJoCo.
SI in physics, millimetres in the geometry builders. No equality, welding or latch event trigger.
"""
from .spec import *
from engine.catalog import part
from xml.etree import ElementTree as xml
import numpy as np, mujoco as mj
JACK=1;PLUG=2;SPRING=4;BLADE=8;TAB=16;FINGER=32;CORD=64;FIX=128;NEAR=256;PUSH=512
def fmt(a):
    if isinstance(a,(list,tuple,np.ndarray)):return ' '.join(map(str,a))
    return str(a)
def node(b,key,**kw):return xml.SubElement(b,key,**{n:fmt(t)for n,t in kw.items() if t is not None})
def mm(a):return np.array(a)*.001
def body(parent,key,t=(0,0,0),a=(0,0,0)):
    return node(parent,'body',name=key,pos=mm(t),euler=a)
class Structure:
 def __init__(self,step_us=100,d=DEFAULT,root=None,stiff=None):
    self.d=d;d.validate()
    self.root=root if root is not None else xml.Element('mujoco',model='8P8C insertion bench')
    if root is None:
        node(self.root,'compiler',angle='radian',autolimits='true',inertiafromgeom='auto')
        node(self.root,'option')
    self.dt=step_us*1e-6
    self.tau=max(.00030,3*self.dt)if stiff is None else stiff
    op=self.root.find('option')
    op.attrib.update(timestep=str(self.dt),integrator='implicitfast',solver='Newton',cone='elliptic',
          impratio='8',iterations='58',tolerance='1e-11',ccd_tolerance='1e-10',ccd_iterations='75')
    def get(n):return self.root.find(n) if self.root.find(n)is not None else node(self.root,n)
    self.w=get('worldbody');self.assets=get('asset');self.act=get('actuator')
 def geom(self,p,name,ty,cat,mask,mu=.19,**attrs):
    return node(p,'geom',name=name,type=ty,contype=cat,conaffinity=mask,condim=3,friction=(mu,.00002,.000001),
        mass=0,solref=(self.tau,1.),solimp=(.959,.9985,.000034,.5,2),**attrs)
 def box(self,p,n,lo,hi,*args,**kw):
    a,b=mm(lo),mm(hi)
    return self.geom(p,n,'box',*args,pos=(a+b)/2,size=abs(b-a)/2,**kw)
 def prism(self,p,n,x,*args,**kw):
    node(self.assets,'mesh',name=n,vertex=mm(x).reshape(-1))
    return self.geom(p,n,'mesh',*args,mesh=n,**kw)
 def _component(self, key, parent):
    source=part('electronics', key)
    self.assets.extend(source.findall('asset/*'))
    for geom in source.iter('geom'):
        geom.set('solref',fmt((self.tau,1.)))
    # The test rig supplies either a free joint or a guided carriage.
    parent.extend(n for n in source.find('worldbody/body') if n.tag!='freejoint')
    return parent
 def socket(self,b,prefix='',springs=True,catch=True):
    if type(self) is Structure and self.d==DEFAULT and springs and catch and not prefix:
        return self._component('rj45_socket',b)
    d=self.d
    for name,l,h in rails(d):
        if name.startswith('catch_')and not catch:continue
        self.box(b,prefix+'j_'+name,l,h,JACK,PLUG|TAB|BLADE|FINGER|CORD|PUSH)
    for s,k in ((1,'b'),(-1,'a')):
        if catch:self.prism(b,prefix+'j_gate_'+k,points(gate_ramp(d),s*d.key_lo/2,s*d.key_hi/2),JACK,TAB|PLUG)
        l=d.mouth_chamfer;v=d.slot/2;w=d.throat/2
        poly=[(0,s*(v+.28)),(l,s*v),(l,s*7.88),(0,s*7.88)]
        self.prism(b,prefix+'j_funnel_'+k,[(x,y,z)for y in (-w,w)for x,z in poly],JACK,PLUG|TAB)
        g=[(0,w+.27),(l,w),(l,6.82),(0,6.82)]
        self.prism(b,prefix+'j_rim_'+k,points(g,4.41*s,7.86*s),JACK,PLUG|TAB)
        self.prism(b,prefix+'j_deck_'+k,points([(x,-y)for x,y in g],s*(d.key_hi/2),7.85*s),JACK,PLUG|TAB)
    # Unbroken dielectric cross-bar in front of the spring comb. Omission admits upside-down plugs.
    self.box(b,prefix+'j_comb',(d.mouth_chamfer,d.throat/2,-4.409),(1.10,5.21,4.409),JACK,PLUG|TAB|FINGER|BLADE)
    self.prism(b,prefix+'j_comb_lip',points([(0,d.throat/2+.27),(d.mouth_chamfer,d.throat/2),
                       (d.mouth_chamfer,5.21),(0,5.21)],-4.405,4.405),JACK,PLUG|TAB|BLADE)
    if springs:
        start,path=d.spring
        for i,z in enumerate(d.pins):
            lead=body(b,prefix+'leaf%d'%i,(start[0],start[1],z))
            node(lead,'inertial',mass=.000015,pos=mm([5.5,-.7,0]),diaginertia=[3e-11,1.75e-10,1.75e-10])
            node(lead,'joint',name=prefix+'contact%d'%i,type='hinge',axis=[0,0,1],stiffness=d.spring_k,damping=d.spring_d,
                    armature=6.e-9,range=(-.025,.205),solreflimit=(.00034,1.))
            for j,(x,y)in enumerate(zip(path,path[1:])):
                self.geom(lead,prefix+'leaf%d_%d'%(i,j),'capsule',SPRING,BLADE|PLUG|TAB,.172,
                        fromto=mm([*x,*y]),size=mm([d.spring_radius]))
    return b
 def plug(self,p,prefix='',ears=True,tab=True):
    if type(self) is Structure and self.d==DEFAULT and ears and tab and not prefix:
        return self._component('rj45_plug',p)
    d=self.d;t=d.height/2;w=d.width/2
    node(p,'inertial',pos=mm([-20.,0,0]),mass=.00492,diaginertia=[7.6e-8,6.3e-7,6.37e-7])
    # Core behind the recessed row of conductive pads. Tip edge relief has its own convex boundaries.
    self.box(p,prefix+'shaft',(-22.50,-t,-w),(-6.57,t,w),PLUG,JACK|FINGER|FIX|NEAR|SPRING)
    self.box(p,prefix+'web',(-6.57,-t,-w),(-.26,2.87,w),PLUG,JACK|FINGER|FIX|NEAR|SPRING)
    self.prism(p,prefix+'nose',[(x,y,z)for y in (-t+.051,2.76)for x,z in nose_ramp(d)],PLUG,JACK|SPRING|FIX|NEAR|FINGER)
    for s,k in ((1,'b'),(-1,'a')):
        self.box(p,prefix+'guide_'+k,(-6.58,2.73,s*4.23),(-.25,t,s*w),PLUG,JACK|FINGER|FIX|NEAR|SPRING)
    for i,z in enumerate(d.pins):
        l=z-d.pad_width/2;h=z+d.pad_width/2
        self.prism(p,prefix+'blade%d'%i,points([(-6.42,2.81),(-.45,2.81),(-.72,d.pad_top),(-6.42,d.pad_top)],l,h),
                   BLADE,SPRING|JACK|FINGER|NEAR,.19)
    # The overmould is a 10.4 mm grip with radiused corners. It deliberately extends behind the face.
    self.box(p,prefix+'mould',(-32.16,-5.21,-5.89),(-22.4,5.21,5.89),PLUG,JACK|FINGER|FIX|NEAR|PUSH,.96)
    self.box(p,prefix+'collar',(-31.85,-4.32,-6.26),(-21.93,4.32,6.26),PLUG,JACK|FINGER|FIX|NEAR,.81)
    for j in range(3):
        self.geom(p,prefix+'boot%d'%j,'cylinder',PLUG,JACK|FINGER|FIX|NEAR,.84,
            pos=mm([-34.05-4.12*j,0,0]),size=mm([4.72-.72*j,2.096]),euler=(0,math.pi/2,0))
    if tab:
        # An actual rotational spring, contacts with the undercut, and an independently pressable paddle.
        self.box(p,prefix+'root',(-2.45,-4.01,-2.98),(-.86,-3.1,2.98),PLUG,JACK|NEAR)
        t=body(p,prefix+'release_tab',d.hinge,(0,0,d.hinge_zero))
        node(t,'inertial',pos=mm([-7.6,-.19,0]),mass=.000049,diaginertia=[1.3e-10,1.14e-9,1.21e-9])
        node(t,'joint',name=prefix+'latch',type='hinge',axis=(0,0,1),range=(-.262,.018),
             armature=2.5e-9,stiffness=d.latch_k,damping=d.latch_d,solreflimit=(.00032,1.))
        self.box(t,prefix+'beam',(-d.latch_length,-.31,-d.latch_width/2),(.1,.31,d.latch_width/2),TAB,JACK|FINGER|PUSH|NEAR|FIX,.16)
        self.box(t,prefix+'release_pad',(-d.latch_length-.16,-.64,-1.67),(-d.latch_length+2.3,.33,1.67),TAB,JACK|FINGER|PUSH|NEAR|FIX,.22)
        if ears:
            for s,k in [(1,'a'),(-1,'b')]:
                self.prism(t,prefix+'ear_'+k,points(wing(d),s*1.52,s*d.rail_width/2),TAB,JACK|FINGER|NEAR|FIX,.13)
    return p
 def model(self):
    text=xml.tostring(self.root,encoding='unicode')
    m=mj.MjModel.from_xml_string(text)
    assert not m.neq
    return m
def coupon(step_us=100,d=DEFAULT,pin=True,ears=True,catch=True,zoff=0.,yoff=0.,flip=False,stiff=None):
    a=Structure(step_us,d,stiff=stiff)
    a.socket(body(a.w,'insert'),springs=pin,catch=catch)
    p=body(a.w,'plug',(0.,yoff,zoff),(math.pi if flip else 0,0,0))
    node(p,'joint',name='slide',type='slide',axis=(1,0,0),damping=.21,armature=.025)
    a.plug(p,ears=ears)
    node(a.act,'position',joint='slide',kp=9800.,kv=28.,forcerange=(-16.,16.),name='load_frame')
    # Free carriage for independently depressing the tab. Its home position does not contact the plug.
    b=body(a.w,'probe',(-3.27,-10.,0))
    node(b,'joint',name='press',type='slide',axis=(0,1,0),damping=.26)
    node(b,'inertial',mass=.004,pos=(0,0,0),diaginertia=(1e-8,1e-8,1e-8))
    a.box(b,'probe_pad',(-.72,-.29,-1.69),(.72,.29,1.69),PUSH,TAB,.18)
    node(a.act,'position',joint='press',kp=8200,kv=10.,forcerange=(-5.,5.),name='release')
    return a
