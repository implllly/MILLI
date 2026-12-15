"""Two independent interfaces. Passive compression of the insulating seat, full articulated lead.
All design values below in millimetres, radians or explicit SI units. Logged at solver frequency.
"""
from runtime_paths import native_name
from .station import *
from . import typea
from .seat import Push,OUT,asdict,json
from .audit import ct,label
from .components import RIDGE,LAND
import hashlib
@dataclass(frozen=True)
class CellSpec(Design):
    item:str='c'
    X:float=392.
    Y:float=-8.
    angle:float=-55.
    ratio:float=50.
    tau:float=125.
    block_k:float=160000.
    block_g:float=1.45
    block_c:float=.9
    press_time:float=.00032
    press_imp:float=.79
    invert:bool=False
    @property
    def depth(self):return 4.80 if self.item=='c'else 8.88
    @property
    def origin(self):return np.array([self.X,self.Y,48.])
    @property
    def R(self):return Rot.from_euler('z',self.angle,degrees=True).as_matrix()
    def theta(self):return np.deg2rad(self.angle)+np.pi*(int(self.hand=='R')if self.flip<0 else self.flip)
    def world(self,u):return self.origin+self.R@np.array(u)
    def tcp(self,xyz):return self.world(np.array(xyz)+[-self.grab,0,self.dz])
@dataclass(frozen=True)
class FormedSpec(CellSpec):
    shield:str='formed4'
def plan(**kwargs):
    if 'shield' in kwargs and (kwargs['shield']!='formed4'or kwargs.get('item','c')!='c'):raise ValueError('shield')
    init=FormedSpec()if 'shield'in kwargs else CellSpec()
    if kwargs.get('item')=='a':
        init=replace(init,item='a',X=410.,Y=-7.,angle=-28.,span=-108.,bias=38.,grab=20.5,dz=-1.75,ratio=200.,latch=23.)
    c=replace(init,**kwargs)
    if c.item not in ('a','c')or c.hand not in('L','R'):raise ValueError('bad cell')
    if c.step_us not in [6.25,12.5,25.,50.]:raise ValueError('time grid')
    return c
def instrument(a,c):
    """Panel and front-connected host. Keep the rear wall clear of the plug and the opening fully cut out."""
    t=body(a.w,'target',c.origin,(0,0,np.deg2rad(c.angle)));typea.receptacle(a,t)
    def box(t,n,lo,hi):a.box(t,n,lo,hi,BOARD,ROBOT|SHELL_CONTACT|WIRE,.44)
    box(t,'case',(15.5,-130.,-41.),(133,43.,6.2))
    box(t,'lipL',(-.65,-130.,-41.),(15.5,-8.25,6.2))
    box(t,'lipR',(-.65,8.25,-41.),(15.5,43.,6.2))
    box(t,'lipU',(-.65,-8.25,3.88),(15.5,8.25,6.2))
    box(t,'lipD',(-.65,-8.25,-41.),(15.5,8.25,-3.88))
    for n,yy,zz,r,dep in [('dial',-27.,-18.,11.,14.),('BNC1',21.,-20.,6.4,13.),('BNC2',34.5,-20.,6.4,13.)]:
        a.geom(t,'control_'+n,'cylinder',BOARD,ROBOT|WIRE|SHELL_CONTACT,.45,pos=mm([-.65-dep*.5,yy,zz]),
             euler=(0,np.pi*.5,0),size=mm([r,dep*.5]))
    for yy in (-111,28):
        for xx in (18,115):box(t,'foot%d_%d'%(xx,yy),(xx-7,yy-6,-46.),(xx+7,yy+6,-41.))
    f=body(a.w,'feed',c.world(c.source()),(0,0,np.deg2rad(c.angle)))
    box(f,'baseplate',(-52,-28,-46),(8,28,-41))
    box(f,'riser',(-38,-14,-41),(-2,14,-17))
    box(f,'locator',(-27.55,-5.,-17),(-12.45,5.,-3.75))
    for sign in (-1,1):
        y=sign*4.56
        box(f,'boot_rail%d'%sign,(-34.5,y-1.16,-17),(-30.8,y+1.16,-.4))
    box(a.w,'vinyl',(112,-438.5,0.),(696,438.5,2.))
    box(a.w,'desk',(-94,-676,-25),(891,710,0.))
def spring_stop(t,c):
    """Local quasi-linear compliance of the backing insert plus attachment.
    The damping and rate are hypotheses for a sensitivity test, not values measured on a real board.
    """
    g=t.find("geom[@name='datum_stop']")
    if c.block_k<=0:return
    t.remove(g);s=body(t,'backing')
    mass=c.block_g*.001
    node(s,'inertial',pos=(.006,0,0),mass=mass,diaginertia=(1.3e-8,1.5e-8,2.0e-8))
    node(s,'joint',name='compression',type='slide',axis=(1,0,0),limited='true',range=(-.00002,.00020),
          stiffness=c.block_k,damping=2*c.block_c*np.sqrt(c.block_k*mass),solreflimit=(.00022,1.))
    # Nose contact retains its own high stiffness. Only axial compression is added.
    if c.press_time>0:
        g.set('solref','%.8f 1'%c.press_time)
        g.set('solimp','%.8f .97 .000034 .5 2'%c.press_imp)
        g.set('priority','2')
    s.append(g)
class Live(Bay):
 def __init__(self,c):
    self.c=c;doc=robot()
    a=Model(Build(part=c.item,step_us=c.step_us,continuous=True,latch_n_mm=c.latch,tau_us=c.tau),root=doc)
    a.formed=isinstance(c,FormedSpec)
    if c.item=='c':
        fixtures(a,c.span,c.bias)
        for key,vec in [('target',[0.,0.,0.]),('feed',c.source())]:
            t=a.w.find("body[@name='%s']"%key)
            t.set('pos',' '.join(map(str,mm(c.world(vec)))))
            t.set('euler','0 0 '+str(np.deg2rad(c.angle)))
    else:instrument(a,c)
    t=a.w.find("body[@name='target']")
    spring_stop(t,c)
    p=body(a.w,'plug',c.world(c.source()+[0,0,.006]),(0,0,np.deg2rad(c.angle)))
    node(p,'freejoint',name='plug_free')
    first=len(p)
    (typec if c.item=='c'else typea).plug(a,p)
    if c.invert:
        # Roll the entire connector. Centreline of the circular lead stays fixed in the machine.
        p.attrib.pop('euler');p.set('quat',' '.join(map(str,np.roll(Rot.from_matrix(c.R@np.diag([1.,-1.,-1.])).as_quat(),1))))
    if c.cord:
        self.rope=attach(a,p,c.cord,c.factor,-7.35 if c.item=='a'else 0.)
        if c.invert:
            joint=p.find("body[@name='usbcord0']");r=Rot.from_quat(np.roll(np.fromstring(joint.get('quat'),sep=' '),-1)).as_matrix()
            joint.set('quat',' '.join(map(str,np.roll(Rot.from_matrix(np.diag([1.,-1.,-1.])@r).as_quat(),1))))
    self.compile(doc)
    self.m.opt.impratio=c.ratio
    self.R=c.R;self.origin=c.origin
    self.bitcount=4 if c.item=='a'else 16
    self.reset()
 def tip_pose(self):return self.R.T@(self.d.site(self.tip).xpos*1000-self.origin)+[self.c.grab,0,-self.c.dz]
 def pose(self):
    q=self.d.qpos[self.j:self.j+7]
    return np.r_[self.R.T@(q[:3]*1000-self.origin),Rot.from_matrix(self.R.T@Rot.from_quat(np.roll(q[3:],-1)).as_matrix()).as_rotvec(degrees=True)]
class Walker(Push):
 factory=Live
 def __init__(self,c):
    super().__init__(c)
    self.log=np.zeros((round(12./self.step),32),float)
    self.cursor=0
    self.intervals=[];self.inputs=[]
    self.labels2=np.array([label(s)for s in self.x.names],np.int32)
    if c.invert and c.item=='c':
        eligible=(self.labels2>=1)&(self.labels2<=16)
        self.labels2[eligible]=17-self.labels2[eligible]
    self.fn=ct.CDLL(str((OUT.parent/native_name('log')).resolve())).measure
    self.fn.argtypes=[ct.c_void_p]*3+[ct.c_int,ct.c_void_p];self.fn.restype=ct.c_int
 def advance(self,m,d,nstep=1):
    k=self.cursor
    self.intervals.append(int(nstep));self.inputs.append(d.ctrl[self.x.active].copy())
    assert k+nstep<=len(self.log)
    assert self.fn(m._address,d._address,self.labels2.ctypes.data,nstep,self.log[k:].ctypes.data)==0
    self.cursor+=nstep
 def finish(self,id):
    self.save(id)
    p=OUT/(id+'-drive.npz');commands=np.stack(self.inputs)
    if not np.array_equal(commands[:,6],commands[:,7]):raise ValueError('asymmetric pad input')
    if np.any(commands<self.m.actuator_ctrlrange[self.x.active,0])or np.any(commands>self.m.actuator_ctrlrange[self.x.active,1]):
        raise ValueError('commands outside actuator limits')
    with p.open('xb')as f:
        np.savez_compressed(f,dwell=np.array(self.intervals),command=commands,time_step=self.step,
                            terminal=self.d.qpos,terminal_vel=self.d.qvel)
    dest=OUT/id;r=self.log[:self.cursor]
    after=r[:,0]>=next((z[1]for z in self.ob if z[0]=='clear'),1.e9)
    carry=(r[:,0]>.54)&(r[:,0]<next((z[1]-.008 for z in self.ob if z[0]=='release'),self.d.time))
    h=r[:,6];n=round(.005/self.step);ids=np.flatnonzero(np.min(r[carry,1:3],axis=1)<.01)
    longest=0 if not len(ids)else max(map(len,np.split(ids,np.flatnonzero(np.diff(ids)>1)+1)))
    pen=r[np.argmax(r[:,10])]
    res=dict(id=id,elapsed=time.perf_counter()-self.clock,steps=self.cursor,dt=self.step,
           pad_min=r[carry,1:3].min(0).tolist(),pad_off_ms=longest*self.step*1000,
           gap_ms=len(ids)*self.step*1000,wrong_pair=r[:,3].max(),unsafe=r[:,7].max(),
           latch_min=r[after,4:6].min(0).tolist() if after.any()else None,peak_stop=h.max(),
           average5_stop=np.convolve(h,np.ones(n)/n,'valid').max(),peak_pad=r[:,1:3].max(),
           penetration_um=pen[10],internal_um=r[:,13].max(),pair=[self.x.names[int(k)]for k in pen[11:13]],
           loaded=int(np.sum(r[after,16:]>.005,axis=1).min())if after.any()else 0,
           max_depth=max(float(z[4][0])for z in self.ob),end=self.x.pose().tolist(),illegal=list(self.illegal),
           back_max_mm=float(max(z[2][self.m.joint('compression').qposadr.item()]for z in self.ob))*1000. if self.c.block_k else 0.)
    fp=OUT/(id+'-meter.npz');np.savez_compressed(fp,raw=r,names=np.array(self.x.names))
    res['sha256']=hashlib.sha256(fp.read_bytes()).hexdigest()
    res['drive_sha']=hashlib.sha256(p.read_bytes()).hexdigest()
    (OUT/(id+'-meter.json')).write_text(json.dumps(res,indent=2))
    print('FINAL',json.dumps(res),flush=True)
def execute(id,design,push,bring=None):
    assert id.isalnum()and not(OUT/(id+'.npz')).exists()
    with (OUT/(id+'-plan.json')).open('x')as f:
        json.dump(dict(id=id,model=asdict(plan(**design)),carry=bring or {},drive=push,
            engine=mj.__version__,source={k:hashlib.sha256(Path('usbbay',k).read_bytes()).hexdigest()for k in ('bring.py','seat.py','station.py','typea.py','typec.py','workcell.py','contact_log.c','emc.py')}),f,indent=2)
    r=Walker(plan(**design))
    print('initial',r.x.pose(),r.x.contacts(),flush=True)
    r.run(**(bring or {}))
    # Never ram a reversed plug into the socket under position control.
    if push is not None:
        assert not r.c.invert or r.c.item=='c'
        r.push(**dict({'axis':4.,'lat':23.,'speed':6.,'ikgain':23.},**push))
    r.finish(id)
if __name__=='__main__':execute(sys.argv[1],*map(json.loads,sys.argv[2:]))
