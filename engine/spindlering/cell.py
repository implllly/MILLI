"""Single-row bearing and split ring around a vertical test spindle.
A free outer race carries a passive inner race. The reserved internal rolling space
is guarded by an annular cage envelope. There is no solid cylinder through the bore.
"""
from .layout import *
from engine.catalog import part
from usbbay.station import robot,ROBOT as STOCK
from edgekey.dynamics import inertial
def segment_points(a,b,tiers):
    return [(math.cos(t)*r,math.sin(t)*r,z)for r,z in tiers for t in (a,b)]
def annular(o,m,a,b,h):
    I=m*(a*a+b*b)*.5e-6
    J=.5*I+m*h**2/12.*1.e-6
    node(o,'inertial',mass=m,pos=[0.,0.,0.],diaginertia=[J,J,I])
class Workbench(Die):
    def geom(self,p,n,ty,cat,mask,mu=.22,**kw):
        o=super().geom(p,n,ty,cat,mask,mu,**kw);c=self.c
        if cat==PAD:
            o.set('priority','2');o.set('solref',f'{c.pad_tau*1.e-6} 1');o.set('solimp',f'{c.foam} .996 .000114 .54 2')
        if cat in (INNER,OUTER):
            o.set('solimp','.954 .998 .000023 .49 2')
        return o
    def rounds(self):
        # Replace the flat feed lands and shoulder probes by round-ended pins.
        # The bearing and ring heights, three sight points and horizontal positions do not change.
        if not self.c.multi:
            flag=self.root.find('option/flag')
            if flag is None:flag=node(self.root.find('option'),'flag')
            flag.set('multiccd','disable')
        if not self.c.round_supports:return
        for k in ('button','pylon','rest'):
            for j in range(3):
                o=self.root.find(".//geom[@name='%s%d']"%(k,j))
                r,h=map(float,o.get('size').split())
                a,b,z=map(float,o.get('pos').split())
                top=z+h
                if k=='button':
                    # A spherical cap proud of the shoulder by 45 um.
                    o.attrib.update(pos=f'{a} {b} {top-r}',type='sphere',size=str(r))
                else:
                    o.attrib.update(pos=f'{a} {b} {z}',type='capsule',size=f'{r} {h-r}')
    def bearing(self):
        c=self.c;h=c.width_b*.5
        p=body(self.w,'bearing',c.world(c.pickup+[0.,0.,c.drop]))
        addrot(p,c.R)
        # Retain the parametric path for off-nominal widths and clearance studies.
        if (c.width_b,c.radius_b,c.outside,c.relief,c.mass)==(12.,10.,21.,.624,.069):
            source=part('industrial','bearing')
            self.assets.extend(source.findall('asset/*'))
            for geom in source.iter('geom'):
                geom.set('solref',f'{self.tau} 1.0')
            p.extend(source.find('worldbody/body'))
            return
        node(p,'freejoint',name='outer_race')
        annular(p,c.mass-.0182,15.08,c.outside,c.width_b)
        tube=body(p,'bush')
        node(tube,'joint',type='hinge',axis=[0.,0.,1.],name='inner_race',damping=2.1e-5)
        annular(tube,.0182,c.radius_b,13.58,c.width_b)
        # Tangent bore, relieved on both faces. Physical shoulder and chamfer remain distinct.
        M=ARMS|REST|TOOLS|BLOCK|SPINDLE
        N=80;d=math.tau/N;r=c.radius_b/math.cos(.5*d);k=c.relief
        for j in range(N):
            a=j*d;b=a+d
            self.prism(tube,'race%d'%j,segment_points(a,b,[(r,-h+k),(r,h-k),(r+k,h),(r+k,-h),(13.42,h),
                    (13.42,-h),(13.59,h-.17),(13.59,-h+.17)]),INNER,M,.091)
        N=120;d=math.tau/N;o=c.outside
        for j in range(N):
            self.prism(p,'rolling%d'%j,segment_points(d*j,d*(1+j),[(18.56,-h+.154),(18.56,h-.154),
               (18.72,-h),(18.72,h),(o-k,-h),(o-k,h),(o,h-k),(o,-h+k)]),OUTER,M,.134)
        for j in range(36):
            self.prism(p,'cage%d'%j,segment_points(j*math.tau/36.,(j+1)*math.tau/36.,[(a,b)for a in (13.574,18.714)for b in (-3.76,3.76)]),SEAL,M,.146)
    def registered(self,p):
        c=self.c
        self.shaft(p)
        # Recess the bulk shoulder by 45 micrometres for a three-point seating witness.
        self.root.find(".//geom[@name='shoulder']").set('pos',f'0. 0. {(c.lower-3.545)*.001}')
        for i in range(3):
            a=i*math.tau/3.+.1771;pt=unit(a)*11.731
            self.geom(p,'button%d'%i,'cylinder',SHOULDER,ARMS|RACE|TOOLS|BLOCK,.159,
                    pos=mm([*pt,c.lower-.513]),size=mm([.81,.513]))
    def station(self):
        c=self.c;p=body(self.w,'spindle',c.at);addrot(p,c.R)
        self.registered(p)
        def skin(parent,n,low,high,k=FRAME):
            self.box(parent,n,low,high,k,RACE|ARMS|TOOLS|BLOCK,.32)
        skin(self.w,'bench',[-71.,-622.,-22.],[850.,645.,0.],MAT)
        skin(self.w,'mat',[98.,-427.,0.],[721.,426.,2.],MAT)
        skin(p,'table',[-73.,-64.,2.-c.Z],[73.,58.,20.-c.Z])
        for i in (-1,1):
            skin(p,'jawplate'+str(i),[-68.,i*38.,20.-c.Z],[68.,i*56.,31.-c.Z])
        def pin(n,r,x,y,lo,hi):
            self.geom(p,n,'cylinder',FRAME,RACE|ARMS|TOOLS|BLOCK,.214,pos=mm([x,y,(lo+hi)*.5]),size=mm([r,(hi-lo)*.5]))
        pin('flange',36.,0.,0.,20.-c.Z,30.-c.Z)
        pin('bearing_housing',25.9,0.,0.,30.-c.Z,c.lower-12.)
        pin('pilot_base',17.05,0.,0.,c.lower-12.,c.lower-6.7)
        for j in range(6):
            x,y=unit(j*math.pi/3.)*31.56;pin('setbolt%d'%j,3.65,x,y,30.-c.Z,34.9-c.Z)
        # Bearing and ring carriers share the workshop coordinate frame but have different datum heights.
        u=body(p,'pickup',c.pickup)
        skin(u,'feed_mount',[-29.,-33.,2.-c.Z-c.cradle[2]],[29.,33.,-18.6],FEED)
        self.geom(u,'seat_body','cylinder',FEED,RACE|ARMS|TOOLS|BLOCK,.24,pos=mm([0.,0.,-13.736]),size=mm([23.44,4.918]))
        for k in range(3):
            x,y=unit(k*math.tau/3.+.035)*19.77
            self.geom(u,'pylon%d'%k,'cylinder',FEED,RACE|ARMS|TOOLS|BLOCK,.213,
                 pos=mm([x,y,-7.55]),size=mm([.76,1.55]))
        v=body(p,'ring_tray',c.ring_source)
        self.supports(v)
        skin(v,'tray_stand',[-21.,-25.,2.-c.Z-c.shelf[2]],[21.,25.,-8.],TRAY)
        self.geom(v,'tray_head','cylinder',TRAY,ARMS|BLOCK|RACE|TOOLS,.31,pos=mm([0,0,-6.25]),size=mm([16.27,2.11]))
        self.ring(c.world(c.ring_source+[0.,0.,.003]),c.R)
        self.bearing()
    def mount(self):
        c=self.c
        for u in self.root.findall('.//worldbody//geom'):
            if u.get('contype')!=str(STOCK):continue
            left='left' in ((u.get('name')or'')+(u.get('mesh')or''))
            u.set('contype',str(LEFT if left else RIGHT))
            u.set('conaffinity',str(SPINDLE|BLOCK|RACE|REST|(RIGHT|TOOLS if left else LEFT|PAD)))
        L=c.R.T@c.orient(0)@TCP_AXES.T
        palm=dual.site('left_tcp').pos*1000.
        for j,link in enumerate(('left_link7','left_link8')):
            side=c.lsign*(1-2*j)
            parent=self.root.find(".//body[@name='%s']"%link)
            home=palm-dual.body(link).pos*1000.-L.T@np.array(c.slot)
            sleeve=body(parent,'adapter%d'%j,home);sleeve.set('gravcomp','1')
            addrot(sleeve,L.T);inertia(sleeve,.00781,[2.4,side*.46,8.61],15.,6.,26.)
            node(sleeve,'site',name='left%d'%j,size=.00015)
            self.pads(sleeve,side,j)
        L=c.R.T@c.orient(1)@TCP_AXES.T
        t=self.root.find(".//body[@name='right_link16']")
        grip=dual.site('right_tcp').pos*1000.
        u=body(t,'expander',grip-L.T@np.array(c.bracket));addrot(u,L.T)
        u.set('gravcomp','1');inertia(u,.052,[-21.,0.,28.],28.,54.,53.)
        node(u,'site',name='rack_axis',size=.0002)
        a=np.array(c.bracket);ax=Ry(c.rtheta)[:,2]
        self.box(u,'guide',[-19.12,-11.08,9.851],[-8.1,11.08,15.22],RIGHT,SPINDLE|RACE|BLOCK|REST|LEFT|PAD,.164)
        for j,(b,e,r)in enumerate([([-14.,0.,14.25],a,5.62),(a,a+ax*59.,6.31)]):
            self.geom(u,'rack_post'+str(j),'capsule',RIGHT,SPINDLE|RACE|BLOCK|REST|LEFT|PAD,.191,fromto=mm([*b,*e]),size=mm([r]))
        if c.enclosure:
            from .dresser import fit
            fit(self,u,L,grip)
        self.tips(u,[dual.joint(i).name for i in (14,15)])
    def pads(self,v,sign,j):
        c=self.c;t=math.radians(c.padAngle);y=c.outside/math.cos(t)-c.gap
        obstacles=SPINDLE|RACE|BLOCK|REST|RIGHT|TOOLS
        for i,pos in enumerate((-1.,1.)):
            for k,z in enumerate((-2.585,2.585)):
                points=[(pos*x,sign*u,z+h)for x in (2.89,9.218)for u in (y-x*math.tan(t),-.67)for h in (-2.07,2.07)]
                self.prism(v,f'pad{j}{i}{k}',points,PAD,obstacles|PAD,c.rubber)
        self.box(v,'carrier%d'%j,[-9.453,-.619*sign,-4.94],[9.453,2.253*sign,5.121],LEFT,obstacles,.294)
        a=c.slot[0]+Ry(c.ltheta)[0,2]*7.45
        pts=[(-9.4,5.01),(9.404,5.01),(a+6.98,c.slot[2]+7.334),(a-6.98,c.slot[2]+7.334)]
        self.prism(v,'neck%d'%j,[(x,y*sign,z)for x,z in pts for y in (.079,2.17)],LEFT,obstacles,.312)
class Module(Arms):
    def __init__(self,c):
        self.c=c;a=Workbench(c,robot());a.mount();a.station();a.rounds()
        self.xml=xml.tostring(a.root,encoding='unicode')
        super().__init__(a.model())
        self.names=[self.m.geom(i).name for i in range(self.m.ngeom)]
        m=self.m
        assert m.neq==0 and m.nu==16 and m.ntendon==2
        assert np.all(m.actuator_trnid[:,0]==np.arange(16))and np.all(m.jnt_qposadr[:18]==np.arange(18))
        for k in ('crown','bearing','bush'):assert m.body_gravcomp[m.body(k).id]==0.
        self.reset()
    def desired(self,u,q=None):
        return np.r_[self.one(self.c,0,u[:4],None if q is None else q[:8]),
             self.one(self.c,1,u[4:8],None if q is None else q[8:16])]
    def reset(self):
        m=self.m;d=self.d;c=self.c
        mj.mj_resetData(m,d)
        q=self.desired(c.home)
        d.qpos[:16]=q;d.ctrl[:]=q;home(c,d)
        mj.mj_forward(m,d)
        np.testing.assert_allclose(d.ten_length,[0.,0.],atol=1.e-12)
        a,b=map(lambda v:d.site(v).xpos*1.e3,('left0','left1'))
        np.testing.assert_allclose(((a+b)*.5-c.at)@c.R,c.home[:3],atol=1.e-5)
        np.testing.assert_allclose((d.site('rack_axis').xpos*1.e3-c.at)@c.R,c.home[4:7],atol=1.e-5)
        for k in ('left0','left1','rack_axis'):np.testing.assert_allclose(d.site(k).xmat.reshape(3,3),c.R,atol=1.e-7)
        if c.enclosure:
            from .dresser import confirm
            confirm(self)
        if d.ncon:raise ValueError(('unexpected initial contact',self.hits()))
    def hits(self):
        return {self.names[i]+'/'+self.names[j]:round(-v*1.e6,3)for(i,j),v in zip(self.d.contact.geom,self.d.contact.dist)}
def diag(c):
    x=Module(c);m=x.m;d=x.d
    print('dimensions',m.ngeom,m.nbody,m.nmeshface,m.nq,m.nv,m.nu,m.neq,m.ntendon,flush=True)
    print('position',d.qpos[:18].round(4),d.ncon,flush=True)
    print('joint order',[(k,m.joint(k).name) for k in range(14,20)],flush=True)
    for j in (1,10,50,200):
        mj.mj_step(m,d,nstep=round(.001*j/m.opt.timestep))
        def show(n):
            a=d.body(n);t=(a.xpos*1000.-c.at)@c.R
            phase=Rot.from_matrix(c.R.T@a.xmat.reshape(3,3)).as_euler('xyz',degrees=True)
            return np.r_[t,phase].round(5)
        print(round(d.time,3),show('crown'),show('bearing'),round(abs(d.qvel).max(),4),d.ncon,str(x.hits())[:150],flush=True)
if __name__=='__main__':diag(Cell(**json.loads(sys.argv[1]))if len(sys.argv)>1 else Cell())
