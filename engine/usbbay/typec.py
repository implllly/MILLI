"""Type-C 16-position GCT-like receptacle. Separate connector shell, tongue, signals and side detents."""
from .components import *
def receptacle(a,s):
    c=a.c;w,h=C.shell;w+=c.width_offset;h+=c.height_offset
    a.tube(s,'shell',w,h,h/2,c.arc,[(0,.10,.30),(.30,0,.30),(4.87,0,.30)],OUTER,MALE|INSERT|LEAF|ENV,c.shell_mu)
    a.box(s,'datum_stop',(4.8,-4.145,-1.25),(7.32,4.145,1.25),OUTER,MALE|INSERT|LEAF|LATCH|GROUND|ENV,c.shell_mu)
    if not c.tongue:return
    # Per-side shoulder relief measured from the real CAD. Tapered tongue and rear dielectric base.
    edges=[(.35,2.925),(.69,3.115),(1.17,3.345),(1.50,3.345),(1.81,3.045),
           (2.79,3.045),(2.98,3.09),(3.20,3.345),(4.8,3.345)]
    if c.continuous:
        # No parting lines across the wiper travel. Shoulder sections touch only on the outside.
        a.side(s,'tongue_wiper',[(.35,-.15),(.35,.15),(.51,.30),(4.8,.30),(4.8,-.30),(.51,-.30)],
               (-2.92,2.92),RIDGE,INSERT|LATCH|MALE|GROUND|LEAF|ENV,c.latch_mu)
    for j,((x1,v1),(x2,v2))in enumerate(zip(edges,edges[1:])):
        if c.continuous:
            for si in (-1,1):
                poly=[(x1,si*2.92),(x1,si*v1),(x2,si*v2),(x2,si*2.92)]
                vertices=[(x,y,sg*(.15 if x==.35 else .30)) for sg in (-1,1)for x,y in poly]
                a.prism(s,f'tongue_{j:02d}_{si}',vertices,RIDGE,INSERT|LATCH|MALE|GROUND|LEAF|ENV,c.latch_mu)
            continue
        poly=[(x1,-v1),(x1,v1),(x2,v2),(x2,-v2)]
        vertices=[(x,y,sg*(.15 if x==.35 else .30)) for sg in (-1,1)for x,y in poly]
        a.prism(s,'tongue_%02d'%j,vertices,RIDGE,INSERT|LATCH|MALE|GROUND|LEAF|ENV,c.latch_mu)
    a.box(s,'rear_tongue',(3.2,-3.26,-.60),(4.8,3.26,.60),PLASTIC,MALE|GROUND|LATCH|INSERT|ENV,c.signal_mu)
    for sign in (-1,1):
        a.side(s,'rear_lead%d'%sign,[(2.93,sign*.295),(3.201,sign*.60),(3.201,sign*.295)],
               (-3.26,3.26),PLASTIC,MALE|GROUND|INSERT|ENV,c.signal_mu)
    for z,sign in enumerate((-1,1)):
        for i,y in enumerate(C.pins):
            x=.8 if abs(y)>1. else 1.30
            # Keep the 0.70 mm contact envelope in Figure 3-1. Pads in the library are too proud.
            if c.continuous:
                a.side(s,f'land{8*z+i:02d}',[(x,sign*.30),(x+.092,sign*.35),(3.195,sign*.35),(3.195,sign*.30)],
                       [y-.125,y+.125],LAND,LEAF|INSERT|MALE|GROUND|ENV,c.signal_mu)
                continue
            a.box(s,f'land{8*z+i:02d}',(x,y-.125,sign*.30),(3.195,y+.125,sign*.35),LAND,
                       LEAF|INSERT|MALE|GROUND|ENV,c.signal_mu)
def plug(a,p):
    c=a.c;w,h=C.plug
    add_inertia(p,.0051,29.,12.,7.)
    a.tube(p,'nose',w,h,h/2,c.arc,[(-6.65,-.216,0),(-.105,-.216,0),(0,-.216,-.10)],MALE,OUTER|LAND|PLASTIC|RIDGE|ENV,c.shell_mu)
    # Housing behind the tongue opening. Edge bevels leave the actual contact window open.
    a.box(p,'insulator',(-6.68,-3.41,-.92),(-4.65,3.41,.92),INSERT,OUTER|LAND|PLASTIC|RIDGE|ENV,c.signal_mu)
    for sign in [-1,1]:
        profile=[(-4.651,sign*.65),(-1.625,sign*.65),(-1.47,sign*.784),(-1.47,sign*.956),(-4.651,sign*.956)]
        a.side(p,'liner%d'%sign,profile,[-3.,3.],INSERT,OUTER|LAND|PLASTIC|RIDGE|ENV,c.signal_mu)
    if c.pins:
        for z,sign in enumerate((-1,1)):
            for i,y in enumerate(C.pins):
                k=8*z+i;name='leaf%02d'%k
                u=a.spring(p,name,(-2.64,y,sign*.344),(0,0,sign),c.leaf_n_mm)
                a.geom(u,'contact%02d'%k,'capsule',LEAF,LAND|OUTER|PLASTIC|ENV,c.signal_mu,
                       size=mm([.175]),fromto=mm([0,-.065,0,0,.065,0]))
        formed=getattr(a,'formed',False)or getattr(c,'formed',False)
        if formed:
            from .emc import build
            build(a,p)
        for z,sign in enumerate(() if formed else (-1.,1.)):
            for i,y in enumerate([-2.10,0.,2.10]):
                k=z*3+i;u=a.spring(p,f'earth{k:02d}',(-.81,y,sign*.535),(0,0,sign),c.shield_n_mm)
                a.geom(u,f'ground{k:02d}','sphere',GROUND,OUTER|RIDGE|LAND|PLASTIC,c.signal_mu,
                       size=mm([.205]),pos=(0,0,0))
    if c.latches:
        for j,sign in enumerate((-1.,1.)):
            # R0.50 specifies the inside bend, not a solid 1 mm ball. Keep the backing inside the shell.
            u=a.spring(p,f'detent{j}',(-2.80,sign*3.01,0),(0,sign,0),c.latch_n_mm,.51)
            turn=np.deg2rad(np.linspace(-33,33,15))
            crown=[(.50*np.sin(t),sign*.50*(1.-np.cos(t)))for t in turn]
            outline=[(-.54,sign*.255),*crown,(.54,sign*.255),(.54,sign*.32),(-.54,sign*.32)]
            a.section(u,f'latch{j}',outline,[-.135,.135],LATCH,OUTER|RIDGE|PLASTIC|ENV,c.latch_mu)
    a.box(p,'mould',(-21.3,-6.,-3.5),(-6.65,6.,3.5),MALE,ENV|OUTER,.72)
    a.geom(p,'boot','capsule',MALE,ENV|OUTER,.63,fromto=mm([-20,0,0,-26.8,0,0]),size=mm([2.86]))
