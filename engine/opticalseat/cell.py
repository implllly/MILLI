"""Coordinated, removable, edge-only lens fingers and internal friction spanner.
Both workpieces are free bodies. The gripper motion and wrist are the only drives.
"""
from .shape import *
from usbbay.station import robot,ROBOT as STOCK
from pistongland.arm import inertia
from metrology.acone import validate
@dataclass(frozen=True)
class Cell(Optic):
    stage:tuple=(98.,3.,5.)
    parked:tuple=(-99.,2.,7.)
    radiusL:float=.282
    radiusR:float=.242
    pitchL:float=1.63
    pitchR:float=1.54
    muL:float=.61
    muR:float=.71
    land:float=.0005
    start_angle:float=0.
    radial_error:tuple=(0.,0.)
    collar_error:tuple=(0.,0.)
    @property
    def capture(self):
        return 2.*math.sqrt((self.radius+self.radiusL)**2-self.pitchL**2)
    @property
    def expand(self):
        return 2.*math.sqrt((self.internal-self.radiusR)**2-self.pitchR**2)
    @property
    def home(self):
        return np.r_[np.array(self.stage)+[0.,0.,15.],34.,np.array(self.parked)+[0.,0.,14.],19.,0.]
    def check(self):
        super().check()
        assert self.lsign**2==self.rsign**2==1 and self.Z>67.
class Fixture(Die):
    def __init__(self,c):
        super().__init__(c,robot())
        for g in self.w.findall('.//geom'):
            if g.get('contype')!=str(STOCK):continue
            left='left'in((g.get('name')or'')+(g.get('mesh')or''))
            g.set('contype',str(LEFT if left else RIGHT))
            g.set('conaffinity',str(HUB|LENS|RIM|NEST|CADDY|BENCH|(DRIVE|RIGHT if left else GRIP|LEFT)))
        self.hands();self.base();self.work()
    def work(self):
        c=self.c;l0=np.array(c.stage)+[*c.radial_error,c.land]
        if c.inverse:l0[2]+=c.z(12.11)
        self.glass(c.world(l0),c.Rm@Ry(180.*c.inverse))
        self.collar(c.world(np.array(c.parked)+[*c.collar_error,c.land]),c.Rm@Rz(c.start_angle))
    def hands(self):
        c=self.c
        for j,keys in enumerate((('left_link7','left_link8'),('right_link17','right_link18'))):
            s='right'if j else'left'
            L=c.Rm.T@c.orient(j)@TCP_AXES.T
            for i,k in enumerate(keys):
                sign=(c.rsign if j else c.lsign)*(1-2*i)
                pos=(dual.site(s+'_tcp').pos-dual.body(k).pos)*1.e3-L.T@c.arm_shift(j)
                parent=self.w.find(".//body[@name='%s']"%k);label=('chuck' if j else'edge')+str(i)
                tip=self.body(parent,label,pos,L.T,gravcomp=1.)
                create(tip,'site',name=label,size=.00012)
                tp=c.arm_shift(j);ahead=Ry(c.rtheta if j else c.ltheta)[:,2]
                inertia(tip,.0117 if j else .0093,tp*.58+ahead*1.8,[14.,4.,24. if j else 18.])
                cat=(DRIVE0 if j else SHOE0)<<i
                opposite=(DRIVE1 if j else SHOE1)>>i
                mask=HUB|LENS|RIM|NEST|CADDY|BENCH|opposite|(LEFT|GRIP if j else RIGHT|DRIVE)
                r,a,mu,ys,zs=(c.radiusR,c.pitchR,c.muR,-1.,(.967,1.55))if j else(c.radiusL,c.pitchL,c.muL,1.,(.601,1.40))
                # Sphere caps protrude from the two side soles. Each pad has two vertical contact rows.
                for h,(x,z) in enumerate(product((-a,a),zs)):
                    self.geom(tip,label+'dot'+str(h),'sphere',cat,mask,mu,pos=mm([x,0.,z]),size=r*.001)
                def box(s,ctr,dims):
                    self.geom(tip,label+s,'box',cat,mask,.271,pos=mm(ctr),size=mm(dims)*.5)
                lo=.833 if j else .426;hi=5.4
                box('claw',[0.,.651*sign*ys,(lo+hi)*.5],[4.26,1.35,hi-lo])
                # Recess the connecting web's lower edge above the highest collar surface.
                lower=4.8;end=tp+ahead*7.
                angles=[(-2.124,.0,lower),(2.124,.0,lower),(-2.124,ys*1.323,lower),(2.124,ys*1.323,lower)]
                angles.extend((end[0]+x,y,end[2])for x,y in product((-3.61,3.61),(.0,2.93)))
                pts=[(x,y*sign,z)for x,y,z in angles]
                self.mesh(tip,label+'web',pts,cat,mask,.238)
    def base(self):
        c=self.c
        def block(p,key,a,b):
            self.geom(p,key,'box',BENCH,MOVING,.291,pos=mm(a),size=mm(b)*.5)
        def disc(p,key,r,z,t):
            self.geom(p,key,'cylinder',BENCH,MOVING,.251,pos=mm([0.,0.,(z+t)*.5]),size=mm([r,(t-z)*.5]))
        block(self.w,'bench',[422.,0.,-11.],[952.,1260.,22.])
        block(self.w,'breadboard',[415.,0.,9.],[690.,890.,18.])
        table=self.body(self.w,'barrel',c.at,c.Rm);self.cell(table)
        floor=18.-c.Z
        block(table,'rail',[0.,0.,floor+5.86],[264.,61.,11.72])
        disc(table,'base',28.,floor+11.72,floor+19.52)
        disc(table,'boss',18.4,floor+19.52,-21.3)
        self.band(table,'guard',[(11.61,-21.3),(18.4,-21.3),(18.4,-12.),(16.,-3.8),(11.61,-3.8)],
                  BENCH,MOVING,.211,n=44)
        for j in range(2):
            k=('carrier'if j else 'tripod')
            point=c.parked if j else c.stage
            obj=self.body(table,k,point)
            disc(obj,k+'base',23.06,floor+11.72-point[2],floor+17.72-point[2])
            disc(obj,k+'post',13.55,floor+17.72-point[2],-9.1)
            disc(obj,k+'top',17.23,-9.1,-3.61)
            cat=CADDY if j else NEST
            for i in range(3):
                a=math.radians(8.+120.*i);r=.302
                self.geom(obj,k+str(i),'capsule',cat,MOVING,.201,
                          fromto=mm([*circle(a,12.11,-3.70),*circle(a,12.11,-r)]),size=.001*r)
class Machine(Arms):
    def __init__(self,c):
        self.c=c;a=Fixture(c).compile()
        self.xml=a.xml
        super().__init__(a.m);m=a.m
        validate(m)
        assert m.nq==30 and m.nv==28 and m.nu==16 and m.neq==0 and m.ntendon==0
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.reset()
    def desired(self,u,q=None):
        s=Frame(self.c)
        l=self.one(s,0,u[:4],None if q is None else q[:8])
        r=self.one(Frame(self.c,u[8]),1,u[4:8],None if q is None else q[8:])
        return np.r_[l,r]
    def hits(self):
        d=self.d
        return [(self.names[i],self.names[j],round(-z*1.e3,6))for (i,j),z in zip(d.contact.geom,d.contact.dist)]
    def verify(self,u):
        c=self.c;m=self.m
        for j in range(2):
            s=c.rsign if j else c.lsign;r=Rz(u[8]if j else 0.)
            for i in range(2):
                t=self.d.site(('chuck'if j else'edge')+str(i))
                expected=u[j*4:j*4+3]+r[:,1]*(s*(1-2*i)*u[j*4+3]*.5)
                np.testing.assert_allclose(c.local(t.xpos),expected,rtol=0.,atol=4.e-6)
                np.testing.assert_allclose(t.xmat.reshape(3,3),c.Rm@r,rtol=0.,atol=1.e-7)
    def reset(self):
        c=self.c;d=self.d;m=self.m
        mj.mj_resetData(m,d)
        d.ctrl[:]=d.qpos[:16]=self.desired(c.home)
        mj.mj_forward(m,d)
        if d.ncon:raise ValueError(('initial contact',self.hits()[:8]))
        self.verify(c.home)
def screen(c):
    t=perf_counter();x=Machine(c);m=x.m;d=x.d;u=c.home
    print('capturing / expansion',c.capture,c.expand,flush=True)
    print('compiled',m.nq,m.nv,m.nbody,m.ngeom,m.nmeshface,m.nu,m.neq,round(perf_counter()-t,2),flush=True)
    for i,(a,b) in enumerate(((0.,0.),(0.,-11.))):
        q=None
        for j in range(61):
            spin=-2.*j if i else 0.
            u=c.home
            u[i*4:i*4+4]=[0.,0.,2.37 if i else 0.,c.expand-.4 if i else c.capture+.2]
            u[8]=spin
            q=x.desired(u,q)
            d.ctrl[:]=d.qpos[:16]=q
            mj.mj_forward(m,d)
            x.verify(u)
            if d.ncon or j%20==0:
                print(i,j,spin,d.ncon,x.hits()[:5],q[8:14].round(3),flush=True)
                if d.ncon:break
            if not i:break
    x.reset()
    for j in range(3):
        t=perf_counter();mj.mj_step(m,d,nstep=1000);print(round((perf_counter()-t)*1000.,2),'us/step',d.time,d.ncon,x.hits()[:8],flush=True)
if __name__=='__main__':screen(Cell(**json.loads(sys.argv[1])if len(sys.argv)>1 else{}))
