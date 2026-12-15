"""Three public arms with a shared frontal workcell. SI units.
Midline is world y=-.25, the base centerline for every public arm.
Only robot-native image sources are allowed. Actuator limits as in Rig.
"""
from contextlib import contextmanager
from dataclasses import dataclass
from .robots import REGISTRY
from .station import Station
from .parts import PARTS
from precision import env,pick,supply
from xml.etree import ElementTree as ET
import numpy as np,threading
MID=-.25
def world(x,y,z):return np.array([x,MID+y,z],dtype=float)
@dataclass(frozen=True)
class Fixture:
    target:tuple
    feeder:tuple
    def goal(self):return world(*self.target,.04)
    def feed(self):return world(*self.feeder,.04)
LAYOUTS={
    'front':Fixture((.350,-.044),(.350,.044)),
    'front_flip':Fixture((.350,.044),(.350,-.044)),
    'diagonal':Fixture((.366,-.034),(.327,.036)),
    'axis':Fixture((.374,0.),(.294,0.)),
    'old':Fixture((.350,0.),(.290,0.))}
@contextmanager
def table(name='front'):
    """One layout per process at a time, always include construction and reset."""
    assert threading.current_thread()==threading.main_thread()
    prev=env.CENTER,pick.ORIGIN,supply.ORIGIN
    assert np.array_equal(prev[0],LAYOUTS['old'].goal())
    assert all(np.array_equal(p,LAYOUTS['old'].feed()) for p in prev[1:])
    spec=LAYOUTS[name]
    assert np.linalg.norm(spec.goal()-spec.feed())>=.059
    try:
        env.CENTER=spec.goal();pick.ORIGIN=spec.feed();supply.ORIGIN=spec.feed()
        yield spec
    finally:
        env.CENTER,pick.ORIGIN,supply.ORIGIN=prev
def make(arm,part,start='pick',*,mode='precision',**kw):
    assert arm in REGISTRY and part in PARTS
    e=Station(arm,part,start=start,mode=mode,**kw)
    camera_manifest(e.cell.m,arm)
    return e
def camera_manifest(m,arm):
    # The policy can only receive RGB from cameras defined on source robot links.
    from .robots import PATH
    path=PATH/REGISTRY[arm].folder/REGISTRY[arm].xml
    doc=ET.parse(path).getroot()
    names=[cam.get('name')for cam in doc.findall('./worldbody/body//camera')]
    assert names==[m.camera(i).name for i in range(m.ncam)]
    assert names==(['wrist_cam']if arm=='l5'else [])
    assert (m.cam_bodyid>0).all()
    return names
def check(e,layout):
    c=e.cell;s=LAYOUTS[layout]
    p=c.target
    assert np.linalg.norm(s.goal()-p)<=.01000001 and p[2]==s.goal()[2]
    np.testing.assert_array_equal(p,c.m.body_pos[c.hid])
    if e.start=='pick':
        np.testing.assert_array_equal(s.feed(),c.m.body('feed').pos)
        np.testing.assert_allclose(s.feed(),e.d.xpos[c.jig_id],atol=1.e-9)
    assert e.arm.ik.pinv_failures==0
