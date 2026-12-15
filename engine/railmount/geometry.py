"""Open channel, fixed hook, elastic lower clip and individual service bays."""
from .form import *
RAIL,BASE,HOOKED,LATCH,PLATE,RACK,NEIGH,TOP,CAP,JAW,ARM,IDLE,OTHER=(1<<i for i in range(13))
UNIT=BASE|HOOKED|LATCH|TOP|CAP
HARD=RAIL|PLATE|RACK|NEIGH
ROBOT=JAW|ARM|IDLE|OTHER
class Geometry(Structure):
    def __init__(self,c,root=None):
        c.check();self.c=c
        super().__init__(c.step,root=root,stiff=max(c.tau,2.12*c.step)*1.e-6)
        self.root.set('model','Unpowered relay panel')
        self.root.find('option').attrib.update(tolerance='1e-10',impratio='8',jacobian='dense',ccd_tolerance='2e-11')
    def geom(self,p,name,ty,cat,mask,mu=.26,**kw):
        e=super().geom(p,name,ty,cat,mask,mu,**kw)
        if cat==JAW:
            e.set('priority','2');e.set('solref',f'{self.c.pad_tau*1.e-6} 1')
            e.set('solimp','.91 .988 .000124 .5 2')
        elif cat in (RAIL,LATCH,HOOKED,BASE):
            e.set('solimp','.963 .999 .000054 .5 2')
        return e
    def wall(self,p,n,points,y,h,*args):
        return self.prism(p,n,[(a,b,c)for a,c in points for b in (y,h)],*args)
    def pin(self,p,n,x,y,z,H,r,*args):
        return self.geom(p,n,'cylinder',*args,pos=mm([x,y,z+H/2]),size=mm([r,H/2]))
    def rail(self,p):
        c=self.c;wid=c.span*.5
        for name,prof in rail_parts(c):
            self.wall(p,'rail_'+name,prof,-wid,wid,RAIL,UNIT|ROBOT,c.mu)
        for i,s in enumerate((-1,1)):
            self.pin(p,'rail_bolt%d'%i,0.,(wid-7.5)*s,-c.rise+c.steel,2.46,4.05,PLATE,UNIT|ROBOT,.31)
    def eject(self,p,b):
        self.wall(p,'eject',[(-21.3,78.8),(-10.04,78.8),(-10.04,88.),(-11.,88.),(-21.3,83.6)],-b,b,CAP,HARD|ROBOT,.35)
    def housing(self,p):
        c=self.c;b=c.width*.5
        def skin(n,x0,x1,z0,z1,t=BASE,y=b):
            self.box(p,n,[x0,-y,z0],[x1,y,z1],t,HARD|ROBOT,c.mu if t==BASE else .35)
        # Separate bearing surface from the bulk case for contact attribution.
        skin('saddle',-17.85,16.01,0.,3.60)
        skin('wide_ledge',-39.,-20.42,-2.19,3.60)
        skin('bridge',-20.42,-17.85,.25,3.60)
        skin('short_ledge',22.34,33.32,-3.64,4.04)
        skin('cover_release',32.92,39.96,3.13,3.79)
        skin('tier0',-39.,16.18,3.6,6.31)
        skin('tier0b',22.34,40.,3.6,6.31)
        skin('tier0c',-39.,40.,6.31,15.)
        for i in (2,4,5):skin('tier%d'%i,*TIERS[i])
        skin('tier1',-20.4,37.63,15.,18.48)
        skin('tier3',-13.9,22.6,36.25,39.68)
        # Clearance for jumpers between tiers. The internal clamps stay recessed.
        for i,(a,bx,z)in enumerate([(-37.,-20.4,15.),(-30.25,-13.9,36.25),(22.6,37.42,36.25)]):
            z0=18.48 if i==0 else 39.68
            skin('clamp%d'%i,a+3.43,bx-3.43,z,z0,BASE,1.72)
        skin('left_retainer',-21.24,-10.71,57.48,78.83)
        skin('right_retainer',15.18,26.78,57.48,78.38)
        skin('relay',-10.71,15.18,65.08,80.42,TOP,b-.125)
        self.eject(p,b)
        skin('visor',15.18,24.17,78.38,80.50,CAP)
        self.geom(p,'indicator','sphere',TOP,HARD|ROBOT,.29,pos=mm([22.48,0.,80.25]),size=mm([1.4]))
        for j,poly in enumerate((
             [(-39.,-2.19),(-39.,-1.),(-33.,-2.19),(-24.,-2.19),(-24.,-3.14),(-35.,-3.14)],
             [(-39.,14.99),(-39.,8.),(-37.25,3.31),(-34.,3.31),(-34.,15.)])):
            self.wall(p,'corner%d'%j,poly,-b+.11,b-.11,BASE,HARD|ROBOT,c.mu)
        if c.hook:
            for n,prof in (('keel',HOOK),('toe',TOOTH)):
                self.wall(p,n,prof,-b+.08,b-.08,HOOKED,HARD|ROBOT,c.mu)
    def latch(self,p):
        # Reduced flexure coordinate. The force law acts only on the moving pawl.
        c=self.c;b=c.width/2-.25;u=body(p,'shoe',[c.bias,0,0])
        mass=.00114
        inertia(u,mass,[24.8,0.,-2.94],21.03,5.7,6.12)
        k=c.rate*1000.
        node(u,'joint',name='flexure',type='slide',axis=(1.,0.,0.),range=mm([-.076,c.travel]),stiffness=k,
             damping=2*c.damping*math.sqrt(k*mass),solreflimit=(.00026,1.),solimplimit=(.95,.999,.000038,.5,2))
        def shell(name,pnts):
            self.wall(u,name,pnts,-b,b,LATCH,HARD|ROBOT,c.mu)
        if c.foot:shell('pawl',CATCH)
        shell('stem',[(16.8,6.26),(18.04,6.26),(19.43,-5.46),(18.28,-5.31)])
        shell('bar',[(18.28,-4.66),(37.98,-4.66),(38.89,-5.52),(36.62,-6.0),(20.09,-6.0),(18.33,-5.26)])
        shell('handle',[(35.4,-5.37),(34.86,.04),(36.33,1.59),(36.72,-2.96),(39.8,-4.44),(39.64,-5.52)])
        shell('nose',[(38.8,-5.36),(39.88,-2.37),(40.66,-2.26),(41.,-4.58),(40.74,-5.22)])
    def free(self,world):
        c=self.c
        p=body(self.w,'base_relay',c.world(c.pickup)if world else c.pickup)
        addrot(p,rotation(c)if world else Rz(c.flip*180.))
        node(p,'freejoint',name='free_base')
        inertia(p,c.mass-.00114,[1.1,0,35.7],62.59,c.width,74.1)
        self.housing(p);self.latch(p)
    def pad(self,p,s):
        c=self.c;b=1 if s>0 else 2
        for j,x in enumerate((-10.3,10.3)):
            self.box(p,f'grip{b}{j}',[x-5.0,-s*c.pad,-5.1],[x+5.0,.42*s,5.1],
                 JAW,HARD|UNIT|IDLE,c.pad_mu)
        self.box(p,'web%d'%b,[-15.38,s*.42,-5.21],[15.38,s*2.04,5.21],ARM,HARD|UNIT|IDLE,.32)
    def nest(self,p):
        c=self.c;x,y,z=c.pickup
        z=z-c.settle_gap
        def block(k,x0,x1,y0,y1,z0,z1):
            self.box(p,'nest_'+k,[x+x0,y+y0,z0],[x+x1,y+y1,z1],RACK,UNIT|ROBOT,.43)
        block('flat',-46.,46.,-28.,28.,2.-c.Z,-c.rise)
        block('rib',-13.,13.,-6.8,6.8,-c.rise,z-.48)
        for j,s in enumerate((-1.,1.)):
            block('land%d'%j,5.9*s,12.9*s,-3.36,3.36,z-.48,z)
            for i,t in enumerate((-1.,1.)):
                block(f'fence{j}{i}',21.88*s,28.98*s,3.49*t,6.63*t,-c.rise,z+13.32)
        for i,s in enumerate((-1.,1.)):
            block('end%d'%i,42.63*s,45.38*s,-6.64,6.64,-c.rise,z+9.4)
    def adjacent(self,p,i,j,y,r=3.1):
        def tier(k,x0,x1,h):
            self.box(p,f'neighbour{i}{j}{k}',[x0,y-r,0.],[x1,y+r,h],NEIGH,UNIT|ROBOT,.32)
        for k,(a,b,h)in enumerate([(-39.,40.,15.),(-32.4,39.8,36.4),(-25.8,32.9,57.6),
                                   (-21.34,26.84,80.5),(-21.34,-10.,88.)]):
            tier(k,a,b,h)
    def plate(self,p):
        c=self.c
        def guard(key,x0,x1,y0,y1,z0,z1):
            self.box(p,key,[x0,y0,z0],[x1,y1,z1],PLATE,UNIT|ROBOT,.33)
        guard('panel',-83.,83.,-129.,129.,-c.rise-2.4,-c.rise)
        for i,s in enumerate((-1.,1.)):
            guard('duct%d'%i,58.35*s,80.7*s,-119.,119.,-c.rise,25.84)
            for t in (-1,1):
                guard(f'foot_{i}_{t}',-79.*s,-67.*s,106.*t,120.*t,2.-c.Z,-c.rise-2.4)
            if i==0:
                for j in range(4):self.adjacent(p,i,j,-c.space-3.1-6.25*j)
            else:
                for j in range(3):
                    y=c.space+j*6.34
                    self.box(p,f'terminal{j}',[-25.5,y,0.],[25.5,y+6.21,37.06],NEIGH,UNIT|ROBOT,.33)
            self.box(p,f'stop{i}',[-23.,s*78.,0.],[23.,s*88.,28.82],NEIGH,UNIT|ROBOT,.38)
    def fixture(self,world=False):
        c=self.c
        p=body(self.w,'fixture',c.at,[0.,0.,math.radians(c.yaw)]) if world else body(self.w,'fixture')
        self.rail(p);self.plate(p);self.nest(p)
        if world:
            self.box(self.w,'mat',[112.,-438.5,0.],[696.,438.5,2.],PLATE,UNIT|ROBOT,.54)
            self.box(self.w,'desk',[-94.,-676.,-25.],[891.,710.,0.],PLATE,UNIT|ROBOT,.42)
        else:self.box(p,'mat',[-272.,-176.,-c.Z],[185.,176.,2.-c.Z],PLATE,UNIT|ROBOT,.54)
        self.free(world)
        return p
