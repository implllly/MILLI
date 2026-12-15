"""Dimensions of the cone, stem and segmented push sleeve. Millimetres unless stated."""
from .model import *
@dataclass(frozen=True)
class Seal(Form):
    tau:float=79.
    compliance:float=.90
    friction:float=.091
    cone_mu:float=.071
    petal_mu:float=.064
    rod_r:float=15.
    groove:float=12.90
    width:float=3.30
    guide_z:float=4.80
    slope:float=15.
    tip:float=11.58
    crown:float=1.04
    lip:float=.171
    x0:float=11.91
    face:float=4.23
    leaf:float=2.3
    preload:float=.242
    stiffness:float=295.
    viscous:float=1.38
    pusher_mass:float=.0031
    offset:float=22.5
    drop:float=.041
    root_material:float=.152
    missing:int=-1
    @property
    def z0(self):return self.width*.5
    @property
    def radians(self):return math.radians(self.slope)
    @property
    def start(self):return self.guide_z+(self.rod_r+self.r0/math.cos(self.radians)-self.R)/math.tan(self.radians)
    @property
    def end(self):return self.guide_z+(self.rod_r-self.tip)/math.tan(self.radians)
    @property
    def apex(self):return self.end+self.crown
    def guard(self):
        super().guard()
        assert self.tip<self.x0 and self.groove+.9<self.rod_r and self.x0<self.rod_r-.8
        assert 2.7<=self.width<=4.1 and 9.<=self.slope<=23. and .06<self.lip<.29
        assert self.x0*math.tan(math.pi/8)>self.face+.15 and .65<self.leaf<3.9
        assert self.apex<22.9
class Press(Die):
    def piston(self,parent):
        c=self.c;r=c.rod_r;h=c.z0;b=c.lip
        # Fixed upper and lower lands. An edge break reduces corner catch.
        self.cylinder(parent,'channel',ROOT,c.groove,-h-.04,h+.04,c.root_material)
        self.shaft(parent,'skirt',[(-14.2,r-.21),(-13.97,r),(-h-b,r),(-h-b*.293,r-.293*b),(-h,r-b)],BASE)
        self.shaft(parent,'upper',[(h,r-b),(h+b*.293,r-.293*b),(h+b,r),(c.guide_z,r)],TOP)
        # Split at the neck. One convex hull through the pilot changes the physical slope.
        self.shaft(parent,'lead',[(c.guide_z,r),(c.end,c.tip)],GUIDE,c.cone_mu)
        self.shaft(parent,'pilot',[(c.end-.016,c.tip),(c.apex-.236,c.tip),(c.apex,c.tip-.235)],GUIDE,c.cone_mu)
    def fingers(self,p):
        c=self.c
        # Each fibre-guided jaw translates radially. Its flat leading surface pushes the O-ring.
        # The moving inner edge follows the actual cone under passive spring force.
        hull=[]
        for x,z in [(.0,.179),(.142,.029),(.233,0.),(c.leaf-.129,0.),(c.leaf,.130),(c.leaf,16.6),(0.,16.6)]:
            w=c.face+x*.335
            hull.extend(([x,-w,z],[x,w,z]))
        create(self.assets,'mesh',name='petal_profile',vertex=mm(hull).ravel(),inertia='convex')
        for i in range(8):
            a=math.tau*i/8.+math.radians(c.offset)
            o=create(p,'body',name='leaf'+str(i),pos=mm([c.x0*math.cos(a),c.x0*math.sin(a),0.]),quat=turn(a))
            create(o,'inertial',mass=c.pusher_mass,pos=mm([.5*c.leaf,0.,12.66]),diaginertia=[1.75e-7,1.65e-7,3.12e-8])
            create(o,'joint',name='spring'+str(i),type='slide',axis='1 0 0',range=mm([0.,5.2]),stiffness=c.stiffness,
                   springref=-c.preload/c.stiffness,damping=c.viscous,solreflimit=[.000181,1.],solimplimit=[.917,.993,.000105])
            if i!=c.missing:
                self.geom(o,'nose'+str(i),'mesh',PETAL,HUB|JAW|RUB|FEED|FRAME|ARM,c.petal_mu,mesh='petal_profile')
                self.geom(o,'ferrule'+str(i),'box',PRESS,RUB|JAW|HUB|FEED|FRAME|ARM,.14,
                          pos=mm([1.28,0.,19.7]),size=mm([1.26,3.21,3.1]))
        # Annular head with a through bore and positive clearance at full stroke.
        for i in range(24):
            a=math.tau*(i+.5)/24.
            self.geom(p,'barrel'+str(i),'box',PRESS,RUB|JAW|HUB|FEED|FRAME|ARM,.23,
                      pos=mm([20.31*math.cos(a),20.31*math.sin(a),18.1]),size=mm([1.781,2.721,6.9]),quat=turn(a))
        create(p,'site',name='face',size=.0001,pos=[0.,0.,0.])
@dataclass(frozen=True)
class Program:
    distance:float=.271
    dx:float=0.
    dy:float=0.
    start:float=23.
    heading:float=0.
    feed:float=.637
    stop:float=.064
    retract:bool=True
    initial:float=.054
    seat:float=.185
    leave:float=.332
    observe:float=.142
    kp:float=12400.
    kd:float=82.
    capacity:float=39.
    mass:float=.134
    short:bool=False
class Rig(Unit):
    def __init__(self,c,p):
        die=Press(c)
        carrier=create(die.w,'body',name='carriage',pos=mm([p.dx,p.dy,p.start]),quat=turn(math.radians(p.heading)))
        create(carrier,'inertial',mass=p.mass,pos=mm([0.,0.,27.2]),diaginertia=[7.41e-5,7.41e-5,4.32e-5])
        create(carrier,'joint',name='stroke',type='slide',axis='0 0 1',range=mm([-p.start-2.,2.]))
        die.fingers(carrier)
        hub=create(die.w,'body',name='piston')
        die.piston(hub)
        die.ring([0.,0.,c.start+c.drop])
        actuate=create(die.root,'actuator')
        create(actuate,'position',name='manual',joint='stroke',kp=p.kp,kv=p.kd,forcelimited='true',forcerange=[-p.capacity,p.capacity])
        self.boot(die,[0.,0.,0.])
        if self.d.ncon:raise ValueError(('initial overlap',self.d.ncon,self.d.contact.dist.min()))
    def profile(self,p):
        c=self.c
        a=p.start
        def seg(name,t,b):
            nonlocal a
            length=round(t*1000.)
            for j in range(length):
                u=(j+1)/length
                yield name,a+(b-a)*(u**3*(10.+u*(6.*u-15.)))
            a=b
        yield from seg('load',p.initial,p.start)
        yield from seg('approach',p.seat,c.start+2.07)
        yield from seg('press',p.feed,p.distance)
        yield from seg('hold',p.stop,p.distance)
        if p.retract:yield from seg('back',p.leave,p.start)
        yield from seg('inspection',p.observe,a)
def summary(c,r):
    return ('e %.5f..%.5f  r %.4f..%.4f  z %.4f..%.4f  roll %.2f  speed %.3f  N %.3f %.3f %.3f %.3f %.3f %.3f  um %.2f'%(
        r[6],r[7],r[19]*1.e3,r[20]*1.e3,r[21]*1.e3,r[22]*1.e3,math.degrees(math.acos(np.clip(r[24],-1.,1.))),
        np.sqrt(r[12]),r[34],r[36],r[38],r[40],r[48],r[76],r[27]*1.e6))
def trial(key,seal=None,program=None):
    c=Seal(**(seal or {}));p=Program(**(program or{}))
    folder=OUT/'sleeve';folder.mkdir(exist_ok=True)
    fn=folder/(key+'.npz');assert not fn.exists()
    a=Rig(c,p);d=a.d;seq=list(a.profile(p));dt=round(.001/c.dt);assert abs(dt*c.dt-.001)<1.e-12
    z=np.empty((len(seq),dt,96));history=[]
    start=perf_counter();prior='';fault=''
    print(key,'cone',c.start,c.apex,'mass',c.mass,'physical step',dt,flush=True)
    for j,(phase,u)in enumerate(seq):
        d.ctrl[0]=.001*(u-p.start)+c.gravity*(p.mass+8.*c.pusher_mass)/p.kp
        try:a.meter.advance(d,z[j])
        except ArithmeticError as ex:
            fault=str(ex);print('solver check',j,fault,flush=True)
            break
        history.append(np.r_[d.time,u,p.start+d.qpos[0]*1.e3,d.actuator_force[0],d.qpos])
        r=z[j]
        if r[:,27].max()>.00046:fault='depth'
        if r[:,7].max()>1.48:fault='stretch'
        if r[:,6].min()<.755:fault='fold'
        if r[:,79].max()>.23:fault='incident'
        if r[:,12].max()>17.**2:fault='speed'
        if phase!=prior or (j%45)==0 or j+1==len(seq)or fault:
            print(j,phase,'face %.3f F %.3f'%(history[-1][2],history[-1][3]),summary(c,r[-1]),fault,flush=True)
        prior=phase
        if fault:break
    num=len(history);wall=perf_counter()-start
    print('duration',key,num,fault,wall,flush=True)
    if num:
        data=z[:num].reshape(-1,96)
        # Keep per-ms means and worst deviations, and exact state at every command boundary.
        agg=data.reshape(num,dt,96)
        with fn.open('xb')as h:np.savez_compressed(h,source=json.dumps({s:sha(s)for s in ['pistongland/sleeve.py','pistongland/model.py',str(a.meter.dll)]}),
             seal=json.dumps(asdict(c)),program=json.dumps(asdict(p)),history=np.stack(history),phases=[k for k,u in seq[:num]],
             avg=agg.mean(1),low=agg.min(1),high=agg.max(1),raw=hashlib.sha256(data.data).hexdigest(),fault=fault,wall=wall)
        print('range',data[:,[7,9,11,12,13,27,30,32,34,36,38,40,48,76,78,79,83,84,92,93]].max(0).round(6),flush=True)
if __name__=='__main__':trial(sys.argv[1],**(json.loads(sys.argv[2])if len(sys.argv)>2 else{}))
