"""AC-One screw insertion with physical free-body contacts. Units SI.
Optional helical collision teeth on a reduced core. No torque fastening.
"""
import xml.etree.ElementTree as ET
from math import cos,sin,pi
import numpy as np
import mujoco as mj
from .arm import add_arm, Arm, _add
PLATE = .040
LENGTH = .012
HEAD = .0022   # half height
RADIUS = .0015
WIDTH = .006
CENTER = np.array([.35,-.25,PLATE])
Z0 = PLATE+HEAD+LENGTH
NSEG = 32

def model_xml(visual=False, clearance=.00035, dt=.001, fingers="pad",thread=0,phase=0.,walls=NSEG,supply=False,tap=None,robot=None,part=None):
    if robot is None:
        r=ET.Element("mujoco",model="AC-One | M3 insertion")
        _add(r,'compiler',angle='radian',inertiafromgeom='auto')
        _add(r,'option',timestep=dt,integrator='implicitfast',cone='elliptic',
             impratio=10,iterations=35,tolerance=1e-10,gravity='0 0 -9.81')
        add_arm(r,visual=visual)
        if fingers=="stl":
            from .physical import vendor_contacts
            vendor_contacts(r)
        elif fingers!="pad": raise ValueError(fingers)
    else:r=robot.root(dt)
    world=r.find('worldbody')
    _add(world,'light',pos=(.4,-.1,.6),dir=(0,0,-1))
    _add(world,'geom',type='plane',size=(1,1,.01),rgba='.14 .15 .18 1',name='floor')
    plate=_add(world,'body',name='fixture',pos=CENTER)
    hole=RADIUS+clearance
    # regular polygon inscribed around a true aperture. Each tangent wall extends
    # outward to a 3.6mm radius. Overlap outside the aperture prevents seam gaps.
    # Separate convex trapezoid prisms avoid overlapping rectangular edges.
    asset=r.find('asset')
    pts=[]
    for z in (-.016,-.000050):
        for x in (hole,.0036):
            for s in (-1,1): pts += [x,s*x*np.tan(pi/walls),z]
    _add(asset,'mesh',name='wedge',vertex=pts)
    for k in range(walls):
        ang=2*pi*k/walls
        _add(plate,'geom',name='wall%d'%k,type='mesh',mesh='wedge',
             quat=(cos(ang/2),0,0,sin(ang/2)),rgba='.33 .52 .62 1',
             solref='.002 1',solimp='.995 .999 .0001',friction='.35 .00005 .00001')
    # Flush load-bearing top lands around the inset bore.
    for i in (-1,1):
        for j in (0,1):
            pos=[0,0,-.008]; pos[j]=i*.0136
            size=[.0022,.025,.008] if j else [.0114,.025,.008]
            if j: size[1]=.0114
            _add(plate,'geom',name='land%d_%d'%(i,j),type='box',size=size,pos=pos,
                rgba='.33 .52 .62 1',solref='.002 1',solimp='.995 .999 .0001',friction='.35 .00005 .00001')
    _add(plate,'geom',name="support",type='cylinder',size=(.025,.012),
         pos=(0,0,-.028),rgba='.14 .24 .34 1')
    if supply:
        from .supply import add_supply
        add_supply(world)
    screw=_add(world,'body',name='screw',pos=(.35,-.25,Z0+.003))
    _add(screw,'freejoint',name='free')
    # Hex socket cap, 6 mm across flat faces. Vertices make bilateral contacts.
    hv=[]
    for z in (-HEAD,HEAD):
        for k in range(6):
            t=k*pi/3
            hv.extend([WIDTH/np.sqrt(3)*cos(t),WIDTH/np.sqrt(3)*sin(t),z])
    _add(asset,'mesh',name='hex',vertex=hv)
    for name,kw in [('cap',dict(type='mesh',mesh='hex',mass=.00079)),
                   ('shank',dict(type='cylinder',pos=(0,0,-HEAD-LENGTH/2),
                     size=(RADIUS,LENGTH/2),mass=.00066))]:
        _add(screw,'geom',name=name,**kw,solref='.002 1',solimp='.995 .999 .00005',
             rgba='.92 .64 .24 1',friction='.45 .00005 .00001')
    _add(screw,'site',name='tip',pos=(0,0,-HEAD-LENGTH),size=.00012,rgba="0 0 0 0")
    if thread:
        from .thread import apply_thread
        apply_thread(r,thread,phase,-HEAD-LENGTH)
    if tap is not None:
        from .tapped import apply_tap
        assert thread and tap.solref>=2*dt-1.e-12
        apply_tap(r,tap,clearance,walls)
    if part is not None:
        assert not thread and tap is None
        part.attach(r,clearance,dt)
    return ET.tostring(r,encoding='unicode')

class Cell:
    def __init__(self,**opts):
        self.m=m=mj.MjModel.from_xml_string(model_xml(**opts))
        self.d=mj.MjData(m)
        self.arm=opts['robot'].drive(m) if opts.get('robot') is not None else Arm(m)
        self.q=m.joint('free').qposadr[0]
        self.sid=m.body('screw').id
        self.tipid=m.site('tip').id
        self.hid=m.body('fixture').id
        self.capid=m.geom('cap').id
        if opts.get('tap') is not None:
            self.socket_ids=frozenset(g for g in range(m.ngeom) if m.geom(g).name.startswith('socket'))
        self.shaftid=m.geom('shank').id
        self.shafts=frozenset([self.shaftid]+[g for g in range(m.ngeom) if m.geom(g).name.startswith(('helix','dowel_'))])
    def init(self,delta=(.003,.002,.004),offset=(0,0),target=CENTER,friction=1.1):
        m,d=self.m,self.d
        mj.mj_resetData(m,d)
        self.target=m.body_pos[self.hid]=target.copy()
        self.xyz=self.target+np.array(delta)+[0,0,HEAD+LENGTH]
        self.arm.reset(d,self.xyz,WIDTH)
        d.qpos[self.q:self.q+3]=self.xyz+[offset[0],0,offset[1]]
        m.geom_friction[self.arm.pad_ids,0]=friction
        mj.mj_forward(m,d)
        self.move(self.xyz,.0048,round(.080/m.opt.timestep))
    def move(self,xyz,gap=.0048,steps=20):
        self.xyz=np.array(xyz)
        self.arm.command(self.d,self.xyz,gap)
        mj.mj_step(self.m,self.d,nstep=steps)
        mj.mj_fwdPosition(self.m,self.d)
    def pose(self):
        head=self.d.xpos[self.sid]
        axis=self.d.xmat[self.sid].reshape(3,3)[:,2]
        return head,head-(LENGTH+HEAD)*axis,axis
    def inspect(self):
        h,t,n=self.pose()
        print('t=%.3f'%self.d.time,'tcp',np.round(1e3*(self.arm.tcp(self.d)-self.target),3),
          'head',np.round(1e3*(h-self.target),3),'tip',np.round(1e3*(t-self.target),3),
          'angle %.3f'%np.degrees(np.arccos(n[2].clip(-1,1))),
          'gap %.4f'%(self.arm.gap(self.d)*1000),'ncon',self.d.ncon)
