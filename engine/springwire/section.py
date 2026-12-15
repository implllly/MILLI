"""Unpowered feed-through spring terminal. All dimensional inputs use mm.
The centreline of the requested position lies on (0,0) and insertion is -Z.
See SOURCES.md for measured envelopes, estimated cross sections and hypotheses.
"""
import math,sys,json,hashlib
from pathlib import Path
from dataclasses import asdict,dataclass,replace
import numpy as np
from ethernet.mechanics import Structure,mj,mm,xml,body,node
from flexlock.fixture import inertia
from edgekey.form import Ry,Rz
from edgekey.geometry import addrot
OUT=Path('experiments/springwire')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def textsha(s):return hashlib.sha256(s.encode()).hexdigest()
# Disjoint contact groups. Only physical contact turns the blade or moves the orange plunger.
SHELL,BUS,LEAF,KEY,GUIDE,FLOOR,WALL,CRIMP,BOOT,GRIP,LINE,PAD,PROBE,ARM,IDLE,NEAR=(1<<i for i in range(16))
PART=CRIMP|BOOT|GRIP|LINE
HAND=PAD|PROBE|ARM|IDLE
SANDBOX=SHELL|BUS|LEAF|KEY|GUIDE|FLOOR|WALL|NEAR
@dataclass(frozen=True)
class Joint:
    step:float=20.
    tau:float=141.
    pitch:float=5.2
    mouth:float=4.74
    socket:float=3.94
    lead:float=2.50
    well:float=2.70
    barrel:float=1.392
    edge:float=.142
    chamfer:float=.174
    crimp:float=10.
    jacket:float=3.60
    length:float=16.
    wire:float=2.50
    seat:float=.735
    contact_layer:float=.205
    pivot:tuple=(-5.69,-6.01)
    end:tuple=(.274,-10.47)
    radius:float=.104
    travel:float=.376
    spring:float=.047
    leaf_damp:float=.000041
    slide:float=1.22
    release_x:float=-5.38
    surface:float=.30
    bite:float=.31
    button_k:float=.162
    pre_gap:float=.014
    blade:bool=True
    back:bool=True
    button:bool=True
    def validate(self):
        assert self.step>0 and self.tau>0 and 2.1<self.lead<self.socket<self.mouth<self.pitch
        assert self.barrel<self.lead and self.edge<self.barrel/3 and 0.<self.chamfer<.45
        assert 1.<self.well<5. and 7.<self.crimp<self.length-2. and self.jacket<self.mouth
        assert self.spring>0. and self.travel>0. and self.slide>=.1
    @property
    def final(self):return self.crimp+self.well+.48
    @property
    def rest(self):return np.array(self.end)-self.pivot

def section(r,e):
    return [(r-e,r),(-r+e,r),(-r,r-e),(-r,-r+e),(-r+e,-r),(r-e,-r),(r,-r+e),(r,r-e)]
def ring(h,r,n=24):
    return [(r*math.cos(t),r*math.sin(t),h)for t in np.arange(n)*math.tau/n]
class Section(Structure):
    def __init__(self,c,root=None):
        c.validate();self.c=c
        super().__init__(c.step,root=root,stiff=max(c.tau,c.step*2.25)*1.e-6)
        self.root.set('model','Unpowered ferrule and blade terminal')
        self.root.find('option').attrib.update(tolerance='2e-11',impratio='10',jacobian='dense',ccd_tolerance='1.2e-11',iterations='62')
    def geom(self,p,name,ty,cat,mask,mu=.18,**kw):
        o=super().geom(p,name,ty,cat,mask,mu,**kw)
        if cat in (LEAF,BUS):
            o.set('priority','2')
            o.set('solimp','.955 .998 .000022 .54 2')
        if cat==PAD:
            o.set('priority','3')
            o.set('solref','0.00046 1')
            o.set('solimp','.9 .98 .000085 .5 2')
        return o
    def wall(self,p,n,points,lo,hi,*args):
        return self.prism(p,n,[(x,y,z)for x,z in points for y in (lo,hi)],*args)
    def core(self,p):
        c=self.c
        if c.back:
            self.wall(p,'bus',[(c.seat,-16.92),(c.seat,-8.27),(c.seat+.21,-7.81),(c.seat+.75,-7.81),(c.seat+.75,-16.92)],-1.67,1.67,BUS,PART|HAND|LEAF,c.surface)
        self.box(p,'stop',[-2.,-1.81,-17.37],[2.34,1.81,-16.92],BUS,PART|HAND,.26)
        for i,sign in enumerate((-1.,1.)):
            self.box(p,'chute%d'%i,[-2.34,1.66*sign,-16.92],[2.12,2.6*sign,-7.55],SHELL,PART|HAND,.26)
        if c.blade:
            x,z=c.pivot
            t=body(p,'blade',(x,0,z));a,b=c.rest
            inertia(t,.000081,[a*.54,0.,b*.40],6.35,3.02,4.67)
            node(t,'joint',name='open',type='hinge',axis=(0,1,0),range=(-.016,c.travel),
                 stiffness=c.spring,damping=c.leaf_damp,armature=3.e-9,solreflimit=(.00017,1.),solimplimit=(.94,.997,.00057,.5,2))
            # End of a bent tongue. The line of action moves as the edge rotates under a pull.
            self.geom(t,'contact_edge','capsule',LEAF,PART|HAND|BUS,c.bite,
                 fromto=mm([a,-1.38,b,a,1.38,b]),size=mm([c.radius]))
            self.wall(t,'blade_flat',[(.35,.52),(1.34,-.51),(a-.054,b+.058),(a-.26,b+.04),(.41,.068)],-1.38,1.38,LEAF,PART|BUS|HAND,c.bite)
            # Small thrust surface on the blade for the physical push-button.
            self.geom(t,'lug','capsule',LEAF,KEY|HAND,.10,
                 fromto=mm([2.55,-1.22,-.66,2.55,1.22,-.66]),size=mm([.425]))
        if c.button:
            k=body(p,'release',(c.release_x,0.,0.))
            inertia(k,.000077,[.63,0.,-3.1],3.05,3.2,6.)
            node(k,'joint',name='push',type='slide',axis=(0.,0.,-1.),range=(0.,c.slide*.001),
                damping=.076,stiffness=c.button_k*1000.,springref=-.00028,solreflimit=(.00018,1.),solimplimit=(.95,.997,.00005,.5,2))
            self.box(k,'keycap',[-1.44,-1.78,-.99],[1.44,1.78,.02],KEY,PART|HAND,.40)
            self.box(k,'pushrod',[-1.12,-1.393,-4.98],[1.12,1.393,-.83],KEY,PART|HAND,.4)
            lo=c.pivot[0]+1.75-c.release_x;hi=c.pivot[0]+2.86-c.release_x
            zb=c.pivot[1]-.66+.425*math.hypot(1.,.22)+c.pre_gap
            self.wall(k,'shoulder',[(lo,zb+.80*.22),(.73,-4.67),(.73,-3.48),(hi,-4.11),(hi,zb-.31*.22)],-1.21,1.21,KEY,LEAF|HAND|PART,.085)
    def nose(self,p):
        c=self.c;r=c.barrel*.5
        a=section(r,c.edge)
        # One convex body for the relieved end and the parallel faces avoids a seam on extraction.
        self.prism(p,'tinned',[(x,y,c.crimp)for x,y in a]+[(x,y,c.chamfer)for x,y in a]+
            [(x*.73,y*.73,0.)for x,y in a],CRIMP,SANDBOX|HAND,.22)
        self.prism(p,'shoulder_insulator',ring(c.crimp,1.04)+ring(c.crimp+.43,1.23)+ring(c.crimp+.94,c.jacket/2.),BOOT,SANDBOX|HAND,.31)
        self.geom(p,'collar','cylinder',BOOT,SANDBOX|HAND,.32,pos=mm([0,0,.5*(c.crimp+.94+c.length)]),size=mm([c.jacket/2.,.5*(c.length-c.crimp-.94)]))
    def inlet(self,p,key=''):
        c=self.c
        n=24;segment=math.tau/n
        # Closed frustums with a recessed collar seat and separate guiding throat.
        stages=[(.0,c.mouth*.5),(-.49,c.socket*.5),(-c.well+.225,c.socket*.5),
                (-c.well,c.lead*.5),(-7.48,c.lead*.5),(-7.84,c.lead*.5+.22)]
        for j in range(n):
            cs=[(math.cos(segment*k),math.sin(segment*k))for k in (j,j+1)]
            for i,((z,w),(t,u))in enumerate(zip(stages,stages[1:])):
                vs=[(x*r,y*r,h)for x,y in cs for h,rad in [(z,w),(t,u)] for r in [rad,2.57/max(abs(x),abs(y))]]
                self.prism(p,key+'bore_%d_%02d'%(i,j),vs,GUIDE,PART|HAND,.245)
        # No top sheet bridging the central bore.
        self.box(p,key+'outer',[2.57,-2.6,-7.84],[4.18,2.6,0.],SHELL,PART|HAND,.24)
        self.box(p,key+'inner',[-3.43,-2.6,-7.84],[-2.57,2.6,0.],SHELL,PART|HAND,.24)
        for j,y in enumerate((-1.,1.)):
            self.box(p,key+'button_wall'+str(j),[-7.21,y*2.08,-6.81],[-3.43,y*2.6,0.],SHELL,PART|HAND,.24)
        self.box(p,key+'sill',[-7.94,-2.60,-5.5],[-7.21,2.60,0.],SHELL,PART|HAND,.24)
