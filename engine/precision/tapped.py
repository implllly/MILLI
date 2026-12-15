"""Half-depth transfer station. Threaded engagement is a separate second task.
SI geometry, +z up. Top datum z=0. Nominal M3 x .5 right hand, flat roots.
Upper 6 mm guide, lower 6 mm female helix, lead-in and runout cut by planes.
"""
from dataclasses import dataclass
from math import sin,cos,sqrt,pi
import numpy as np
from .arm import _add
from .thread import PITCH,MAJOR
GUIDE=.006
END=.012
MINOR=MAJOR-5*sqrt(3)*PITCH/16  # half of D1
CROWN=PITCH/8
SPAN=CROWN+(MAJOR-MINOR)/sqrt(3)
AF=.00256
SOCKET_DEPTH=.0020

@dataclass(frozen=True)
class Tap:
    segments:int=48
    allowance:float=.000040  # radial offset applied to the nominal internal profile
    clock:float=0.
    socket:bool=True
    mu:float=.32
    solref:float=.002
    core_sides:int=0

def wedge(hole,outer,bottom,top,walls):
    pts=[]
    for z in (bottom,top):
        for x in (hole,outer):
            for sign in (-1,1):pts.extend((x,sign*x*np.tan(pi/walls),z))
    return pts

def internal_segment(n,allowance):
    pts=[]
    # Overlap the base by 10 microns with the liner. This lies outside
    # the male envelope and closes the back of each helical tooth.
    for i in (0,1):
        theta=-2*pi*i/n
        for r,w in [(MINOR+allowance,CROWN),(MAJOR+allowance+.000010,SPAN+.000010/sqrt(3))]:
            for sign in (-1,1):
                pts.append((r*cos(theta),r*sin(theta),-i*PITCH/n+sign*w))
    return np.array(pts)

def clipped(points,low,high):
    # Intersection of a convex hull with axial halfspaces. Every new vertex
    # lies on an original segment. Redundant points are discarded by Qhull.
    keep=[p for p in points if low<=p[2]<=high]
    for bound in (low,high):
        for a in points:
            if a[2]>=bound:continue
            for b in points:
                if b[2]<=bound:continue
                keep.append(a+(b-a)*((bound-a[2])/(b[2]-a[2])))
    x=np.unique(np.round(keep,13),axis=0)
    if len(x)<4 or np.linalg.matrix_rank(x-x[0],tol=1.e-11)<3:return None
    return x

def ring_part(start,end,bottom,top):
    pts=[]
    for z in (bottom,top):
        for angle in (0,pi/3):
            for af in (start,end):
                r=af/sqrt(3)
                pts.append((r*cos(angle),r*sin(angle),z))
    return np.array(pts)

def hex_socket(root):
    # Keep the measured envelope approximation and its fixed inertial tensor.
    # Split only the physical cap volume; there is no solid geometry in the socket.
    asset=root.find('asset')
    screw=root.find(".//body[@name='screw']")
    cap=screw.find("geom[@name='cap']")
    assert cap is not None
    h=.0022
    floor=h-SOCKET_DEPTH
    v=[(r*cos(k*pi/3),r*sin(k*pi/3),z) for z in (-h,floor)
       for r in [.006/sqrt(3)] for k in range(6)]
    _add(asset,'mesh',name='cap_base',vertex=np.ravel(v))
    cap.set('mesh','cap_base')
    _add(asset,'mesh',name='hex_keyway',vertex=ring_part(AF,.006,floor,h).ravel())
    for i in range(6):
        cfg=dict(cap.attrib)
        cfg.update(name=f'socket{i}',mesh='hex_keyway',mass=0,quat=(cos(i*pi/6),0,0,sin(i*pi/6)))
        _add(screw,'geom',**cfg)

def apply_tap(root,spec:Tap,clearance,walls):
    assert spec.segments%4==0 and 12<=spec.segments<=192
    assert .0<=spec.allowance<.00010
    assert .0<spec.solref<=.01
    asset=root.find('asset')
    plate=root.find(".//body[@name='fixture']")
    guide=asset.find("mesh[@name='wedge']")
    guide.set('vertex',' '.join(map(str,wedge(MAJOR+clearance,.0036,-GUIDE,-.000050,walls))))
    _add(asset,'mesh',name='lower_liner',vertex=wedge(MAJOR+spec.allowance,.0036,-.016,-GUIDE,walls))
    # A separate full liner reaches the rear of the workpiece, below the female runout.
    extra=dict(type='mesh',group=5,mass=0,solref=(spec.solref,1),
               solimp='.995 .999 .00010',friction=(spec.mu,.00005,.00001),rgba='.23 .44 .47 1')
    for i in range(walls):
        ang=2*pi*i/walls
        _add(plate,'geom',name=f'liner{i}',mesh='lower_liner',
             quat=(cos(ang/2),0,0,sin(ang/2)),**extra)
    n=spec.segments
    shell=internal_segment(n,spec.allowance)
    runs=round((END-GUIDE)/PITCH)
    assert abs(runs*PITCH-(END-GUIDE))<1e-10
    _add(asset,'mesh',name='internal_tooth',vertex=shell.ravel())
    label=0
    for k in range(-n,(runs+1)*n):
        # z changes by +pitch for each positive full turn in world angle.
        theta=spec.clock-2*pi*(k%n)/n
        z=-GUIDE-k*PITCH/n
        if z+shell[:,2].min()>=-GUIDE-1e-12 or z+shell[:,2].max()<=-END+1e-12:continue
        name='internal_tooth'
        if z+shell[:,2].max()>-GUIDE+1e-12 or z+shell[:,2].min()<-END-1e-12:
            points=clipped(shell,-END-z,-GUIDE-z)
            if points is None:continue
            name='leadpiece'+str(label)
            # The static fixture geoms all have mass=0. Tiny end cuts can
            # be below MuJoCo's volume threshold at fine resolution. Use
            # surface inertia for compiler centering only, keeping every
            # convex collision vertex. Never rescale or delete the fragment.
            opts={}
            if np.prod(np.ptp(points,axis=0))<4.e-15 or n>96:
                assert extra['mass']==0
                opts['inertia']='shell'
            _add(asset,'mesh',name=name,vertex=points.ravel(),**opts)
        _add(plate,'geom',name='female'+str(label),mesh=name,pos=(0,0,z),
             quat=(cos(theta/2),0,0,sin(theta/2)),**extra)
        label+=1
    assert runs*n<=label<(runs+1)*n
    if spec.socket:hex_socket(root)
    if spec.core_sides:
        from .thread import ROOT
        ncore=spec.core_sides
        assert ncore>=24 and ncore%4==0
        theta=np.arange(ncore)*2.*pi/ncore
        cross=np.column_stack([ROOT*np.cos(theta),ROOT*np.sin(theta),np.zeros(ncore)])
        vertices=np.vstack((cross-[0.,0.,.006],cross+[0.,0.,.006]))
        _add(asset,'mesh',name='polygon_root',vertex=vertices.ravel())
        core=root.find(".//geom[@name='shank']")
        core.set('type','mesh')
        core.set('mesh','polygon_root')
        core.attrib.pop('size')
    # Set the same time constant on both sides of all workpiece contacts.
    if spec.solref!=.002:
        for b in ('screw','fixture','feed'):
            for g in root.findall(".//body[@name='%s']/geom"%b):
                g.set('solref',f'{spec.solref} 1')
