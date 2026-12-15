"""Right handed single-start M3x0.5, SI. Developed flanks, flat root approximation.
The screw's full 6D mass tensor is held at the envelope control value.
"""
import xml.etree.ElementTree as ET
from math import pi,sin,cos,sqrt
import numpy as np
import mujoco as mj
from .arm import _add

PITCH=.0005
MAJOR=.0015
HEIGHT=17*sqrt(3)*PITCH/48
ROOT=MAJOR-HEIGHT
CREST=PITCH/16
BASE=CREST+HEIGHT/sqrt(3)
RUNS=23
START=PITCH/2

def segment(n):
    vs=[]
    for i in (0,1):
        a=2*pi*i/n
        for r,w in [(ROOT,BASE),(MAJOR,CREST)]:
            for side in (-1,1):
                vs.append([r*cos(a),r*sin(a),i*PITCH/n+side*w])
    return np.asarray(vs)

def apply_thread(root,n,phase,tip):
    assert 12<=n<=192 and n%4==0 and np.isfinite(phase)
    m=mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    b=m.body('screw')
    obj=root.find(".//body[@name='screw']")
    _add(obj,'inertial',pos=b.ipos,quat=b.iquat,mass=float(b.mass[0]),diaginertia=b.inertia)
    core=obj.find("geom[@name='shank']")
    core.set("size",str(ROOT)+" "+core.get("size").split()[1])
    core.set("group","4")
    core.set("mass","0")
    obj.find("geom[@name='cap']").set('mass','0')
    _add(root.find('asset'),'mesh',name='tooth',vertex=segment(n).ravel())
    base={k:core.get(k) for k in ['rgba','solref','solimp','friction','group','mass']}
    for k in range(RUNS*n):
        angle=2*pi*(k%n)/n+phase
        _add(obj,'geom',name=f'helix{k}',type='mesh',mesh='tooth',
             pos=(0.,0.,tip+START+k*PITCH/n),quat=(cos(angle/2),0,0,sin(angle/2)),**base)
