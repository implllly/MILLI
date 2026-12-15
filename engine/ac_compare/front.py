"""Opt-in AC-One RJ45 variants. Unchanged contact-based latch, connector mechanics and scoring.
Frozen all-bodies comparisons continue to refer to the original right station in a separate checkout.
"""
from model_paths import model_path
from dataclasses import dataclass,asdict,replace
from pathlib import Path
from xml.etree import ElementTree as ET
from types import SimpleNamespace
from scipy.spatial.transform import Rotation as R
import numpy as np
import mujoco as mj
from ethernet.cell import Setup
from ethernet.mechanics import FINGER,JACK,PLUG,BLADE,TAB,CORD,FIX,NEAR,fmt,node
DATA=Path('workbench/precisioncell/data')
VIEWS=('head','left_wrist')
# Keep yaw in degrees and location in mm. +y is the robot's left. Heights, port order and left wrist are fixed.
CELLS={'left_inline':(340.,-30.,-108.,True),'left_flip':(322.,-119.,-88.,True),'left_across':(340.,-30.,-108.,False),
       'left_front':(400.,50.,40.,False),'left_center':(410.,45.,45.,False),
       'left_open':(310.,-105.,-110.,False)}
# Reference idle posture mirrored about the base x-z plane with the fingers exchanged.
PARK=np.array([-.005933090968320176,1.6899443933443,1.3497511889662321,-1.230603122416829,0.,
               -.005933090968320176,.018,.018])
@dataclass(frozen=True)
class Left(Setup):
    side:str='L'
def optics():
    import json
    raw=json.loads((DATA/'dual.json').read_text())
    return {k:raw[k]for k in VIEWS}
def used(arm,layout):
    return arm=='ac'and layout.removesuffix('_jitter')in CELLS
def setup(c,layout,seed):
    cx,cy,angle,flip=CELLS[layout.removesuffix('_jitter')]
    a=replace(Left(**asdict(c)),angle=angle,cx=cx,cy=cy,reach=336.,beta=11.,flip=flip)
    if not layout.endswith('_jitter'):return a
    rng=np.random.default_rng(np.random.SeedSequence([int(seed),4062]))
    return replace(a,cx=cx+rng.uniform(-6.,6.),cy=cy+rng.uniform(-7.,7.),
        angle=angle+rng.uniform(-3.,3.),length=a.length+rng.uniform(-3.,3.),lateral=a.lateral+rng.uniform(-3.,3.))
def left_root(c):
    if c.k!='ac' or c.side!='L':raise ValueError('expected AC-One left geometry')
    # Use the calibrated left arm's own STLs, inertias, jaw hulls and optical transform.
    path=DATA/'dual.xml';root=ET.parse(path).getroot()
    root.find('compiler').set('meshdir',model_path(DATA.resolve()))
    m=mj.MjModel.from_xml_path(model_path(path));d=mj.MjData(m);d.qpos[8:16]=PARK;mj.mj_forward(m,d)
    asset=root.find('asset');act=root.find('actuator')
    for a in list(act):
        if a.get('joint','').startswith('right_'):act.remove(a)
    for mesh in list(asset):
        if mesh.get('name','').startswith('right_link')and '_hull_'in mesh.get('name'):asset.remove(mesh)
    fingers=['left_link7','left_link8'];mask=JACK|PLUG|BLADE|TAB|CORD|FIX|NEAR
    for b in root.findall('.//worldbody//body'):
        name=b.get('name','')
        if name.startswith('right_link'):
            i=m.body(name).id;j=m.body_parentid[i];mat=d.xmat[j].reshape(3,3)
            pos=mat.T@(d.xpos[i]-d.xpos[j])
            quat=np.roll(R.from_matrix(mat.T@d.xmat[i].reshape(3,3)).as_quat(),1)
            b.attrib.update(pos=fmt(pos),quat=fmt(quat),gravcomp='0')
            for a in list(b):
                if a.tag in ('inertial','joint','camera','site')or(a.tag=='geom'and a.get('group')=='3'):b.remove(a)
            # Include a separate idle-arm guard bit. A moving arm may hit a parked arm.
            node(b,'geom',name='guard_'+name,type='mesh',mesh=name,mass=0,contype=FINGER|1024,
                conaffinity=mask|FINGER,group=3,rgba='0 0 0 0')
        if name.startswith('left_link'):
            if name in fingers:
                for g in b.findall('geom'):
                    if g.get('group')=='3':g.attrib.update(contype=str(FINGER),conaffinity=str(mask))
            else:
                node(b,'geom',name='guard_'+name,type='mesh',mesh=name,mass=0,contype=FINGER,conaffinity=mask,
                    group=3,rgba='0 0 0 0')
    spec=SimpleNamespace(wrist='left_link6',fingers=fingers,tcp=(.15297,.001786,0.),n=6,sign=1,bias=0.,
           rotation=[[0,0,-1],[0,-1,0],[-1,0,0]])
    home=np.array([-.45,2.1,1.7,-1.14,0.,1.3 if c.flip or c.angle>0. else -1.45])
    return root,spec,home
def open_cell(layout='left_inline',profile='rgb_proprio',command='joint',horizon=1,hz=50,width=640,samples=8,threads=3):
    from precisionbench import ProtocolSpec,make
    from precisionbench.ethernet import TASK
    if not used('ac',layout):raise ValueError('unknown left layout')
    views=VIEWS if profile in ('rgb','rgb_proprio')else()
    return make(TASK,ProtocolSpec(observation=profile,command=command,horizon=horizon,hz=hz,
        width=width,samples=samples,render_threads=threads,cameras=views,start='feed'),arm='ac',layout=layout,precision='full')
