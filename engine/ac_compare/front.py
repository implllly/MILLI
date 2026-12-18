"""Opt-in AC-One RJ45 variants. Unchanged contact-based latch, connector mechanics and scoring.
Frozen all-bodies comparisons continue to refer to the original right station in a separate checkout.
"""
from dataclasses import dataclass,asdict,replace
from pathlib import Path
import numpy as np
from ethernet.cell import Setup
from ethernet.arms import make_root
DATA=Path('workbench/precisioncell/data')
from robot_views import AC_VIEWS as VIEWS
# Keep yaw in degrees and location in mm. +y is the robot's left.
CELLS={'left_inline':(340.,-30.,-108.,True),'left_flip':(322.,-119.,-88.,True),'left_across':(340.,-30.,-108.,False),
       'left_front':(400.,50.,40.,False),'left_center':(410.,45.,45.,False),
       'left_open':(310.,-105.,-110.,False)}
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
    root,spec,_=make_root(c.k,c.step_us*1e-6,side="left")
    home=np.array([-.45,2.1,1.7,-1.14,0.,1.3 if c.flip or c.angle>0. else -1.45])
    return root,spec,home
def open_cell(layout='left_inline',profile='rgb_proprio',command='joint',horizon=1,hz=50,width=640,samples=8,threads=3):
    from precisionbench import ProtocolSpec,make
    from precisionbench.ethernet import TASK
    if not used('ac',layout):raise ValueError('unknown left layout')
    views=VIEWS if profile in ('rgb','rgb_proprio')else()
    return make(TASK,ProtocolSpec(observation=profile,command=command,horizon=horizon,hz=hz,
        width=width,samples=samples,render_threads=threads,cameras=views,start='feed'),arm='ac',layout=layout,precision='full')
