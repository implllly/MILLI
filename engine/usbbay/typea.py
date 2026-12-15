"""Molex 67643 Series-A socket and polarised cable. Units mm.
Library solid sections in the PCB frame, with an equivalent compliance model at each contact.
The shield windows are real holes. No snap, target constraints or force event triggers.
"""
from .components import *
def receptacle(a,s):
    c=a.c;w,h=A.shell
    w+=c.width_offset;h+=c.height_offset
    a.tube(s,'shell',w,h,.32,c.arc,[(0,.28,.58),(.44,0,.30),(8.88,0,.30)],OUTER,MALE|INSERT|LAND|ENV,c.shell_mu)
    a.box(s,'datum_stop',(8.88,-6.25,-2.56),(14.68,6.25,2.56),OUTER,MALE|INSERT|LAND|ENV,c.shell_mu)
    if c.tongue:
        # Keyed upper half. Height/width chamfers reproduced from sections of the STEP model.
        v=[(x,k*half,z)for x,half,lo,hi in [(.50,5.25,.30,1.54),(.80,5.55,0.,1.84),(8.88,5.55,0.,1.84)]for k in (-1,1)for z in (lo,hi)]
        a.prism(s,'tongue_key',v,RIDGE,MALE|INSERT|LAND|ENV,c.signal_mu)
    if c.pins:
        for j,y in enumerate(A.pins):
            p=a.spring(s,'wiper%d'%j,(3.94,y,-.707),(0.,0.,1.),c.leaf_n_mm,.84)
            # Convex crown, R ~0.94 mm at the tip. Exposed electrical contact only on the underside.
            sec=[(-1.14,.61),(-.55,.127),(-.32,.046),(-.16,.009),(0.,0.),(.18,.01),(.43,.043),(.87,.123),(1.67,.30),(1.67,.5),(-1.14,.755)]
            a.side(p,'contact%02d'%j,sec,[-.46,.46],LEAF,LAND|MALE|INSERT|ENV,c.signal_mu)
    if c.latches:
        # The relaxed top tangs project 0.41 mm into the plug wall. Bottom tangs clear by just 0.01.
        for z,(x,low,sg)in enumerate([(3.34,1.84,1.),(1.785,2.26,-1.)]):
            for j,yy in enumerate([-3.5,3.5]):
                p=a.spring(s,'catch%d%d'%(z,j),(x,yy,low*sg),(0.,0.,sg),c.latch_n_mm,.78)
                profile=[(-1.56,.66),(-.34,.1),(-.18,.031),(0.,0.),(.19,.036),(.75,.262),(1.75,.436),(1.8,.77),(-1.56,.97)]
                a.side(p,'latch%d'%(z*2+j),[(xx,sg*zz)for xx,zz in profile],[-.78,.78],LATCH,MALE|INSERT|ENV,c.latch_mu)
        for j,h in enumerate([-1,1]):
            p=a.spring(s,'finger_gnd%d'%j,(6.24,h*5.59,0),(0,h,0),.54*c.latch_n_mm,.87)
            profile=[(-3.56,.65),(-.24,.017),(0.,0.),(.2,.027),(.93,.43),(1.1,.84),(-3.56,.97)]
            a.section(p,'ground%d'%j,[(x,h*y)for x,y in profile],[-.72,.72],GROUND,MALE|ENV,c.shell_mu)
def plug(a,p):
    c=a.c;w,h=A.plug;th=.315
    add_inertia(p,.0072,36.,14.5,7.5)
    mask=OUTER|LEAF|LATCH|GROUND|RIDGE|ENV
    for i,sg in enumerate([-1,1]):
        # Top/bottom sheet with two matching pierced holes per face.
        rails=[(-5.36,-4.75,-12.,0.),(-2.25,2.25,-12.,0.),(4.75,5.36,-12.,0.)]
        for y in [-3.5,3.5]:
            rails+=[(y-1.25,y+1.25,-5.16,0.),(y-1.25,y+1.25,-12.,-7.16)]
        for j,(y1,y2,x1,x2)in enumerate(rails):
            sec=[(x1,1.935),(x1,2.25),(x2-.13,2.25),(x2,2.12),(x2,1.935)] if x2==0 else [(x1,1.935),(x1,2.25),(x2,2.25),(x2,1.935)]
            a.side(p,'nose_%d_%d'%(i,j),[(x,sg*z)for x,z in sec],[y1,y2],MALE,mask,c.shell_mu)
        a.section(p,'side_%d'%i,[(x,sg*y)for x,y in [(-12.,5.685),(-12,6.),(-.13,6.),(0,5.87),(0,5.685)]],[-1.61,1.61],MALE,mask,c.shell_mu)
        for jt,sy in enumerate([-1.,1.]):
            u=np.linspace(0,math.pi/2,c.arc+1)
            for j in range(c.arc):
                v=[(x,sy*(5.36+r*math.cos(t)),sg*(1.61+r*math.sin(t)))for t in u[j:j+2]for x in (-12.,0.)for r in [.64-th,.64]]
                a.prism(p,'corner_%d%d_%02d'%(i,jt,j),v,MALE,mask,c.shell_mu)
    # Lower insulating shoe and four gold pads. Return and VBUS first, central data pair second.
    a.side(p,'insulator',[(-12.,-1.82),(-.38,-1.82),(-.38,-.52),(-.84,-.235),(-12.,-.235)],[-5.47,5.47],INSERT,OUTER|RIDGE|LEAF|LATCH|ENV,c.signal_mu)
    for j,y in enumerate(A.pins):
        front=-1.24 if abs(y)>2. else -2.24
        a.side(p,'land%02d'%j,[(-8.65,-.235),(-8.65,-.16),(front-.12,-.16),(front,-.235)],[y-.5,y+.5],LAND,OUTER|LEAF|RIDGE|ENV,c.signal_mu)
    a.box(p,'mould',(-28.,-7.25,-3.75),(-12.,7.25,3.75),MALE,ENV|OUTER,.72)
    a.geom(p,'boot','capsule',MALE,ENV|OUTER,.65,fromto=mm([-26,0,0,-34,0,0]),size=mm([3.14]))
