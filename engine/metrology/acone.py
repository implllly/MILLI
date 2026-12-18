"""Validate the installed AC-One against the rig and its rated URDF speeds."""
from engine.milli_robots.rig import compile_model
from pathlib import Path
from xml.etree import ElementTree as ET
import numpy as np
import ctypes as ct
from functools import lru_cache
URDF=Path('assets/acone/acone.urdf')
@lru_cache(maxsize=1)
def limits():
    x=ET.parse(URDF).getroot()
    names=['left_joint'+str(i) for i in range(1,9)]+['right_joint'+str(i)for i in range(11,19)]
    z={a.get('name'):a.find('limit')for a in x.iter('joint')}
    speed = [float(z[k].get('velocity')) for k in names]
    m, _, _ = compile_model('ac')
    return np.vstack((m.jnt_range.T, speed, m.actuator_forcerange[:, 1]))
def validate(m):
    lo,hi,vel,effort=limits()
    if m.nu!=16 or not np.array_equal(m.actuator_trnid[:,0],np.arange(16)):raise ValueError('not the AC pair')
    assert np.all(m.jnt_range[:16,0]>=lo)and np.all(m.jnt_range[:16,1]<=hi)
    assert list(m.jnt_qposadr[:16])==list(range(16))==list(m.jnt_dofadr[:16])
    for j in range(16):
        assert m.joint(j).name.startswith('left_'if j<8 else'right_')
    assert np.array_equal(vel,([5.5]*3+[20.]*3+[.053]*2)*2)
    assert m.actuator_forcelimited.all()
    np.testing.assert_array_equal(m.actuator_forcerange, np.column_stack((-effort, effort)))
def summary(d,m):
    validate(m);lo,hi,speed,effort=limits()
    assert np.isfinite(d).all()and d.shape==(81,)and d[0]>0
    ratio=d[1:17]/speed;factor=d[33:49]/effort
    return dict(ticks=int(d[0]),joint_names=[m.joint(j).name for j in range(16)],
         speed_ratio=float(max(ratio)),effort_ratio=float(max(factor)),peak_v=d[1:17].tolist(),peak_force=d[33:49].tolist(),
         speed_ticks=d[17:33].astype(int).tolist(),force_ticks=d[49:65].astype(int).tolist(),position_excess=d[65:81].tolist(),
         speed=bool(max(ratio)<=1.),effort=bool(max(factor)<=1.+1.e-9),travel=bool(max(d[65:])<1.e-8))
def report(r,rate):
    assert r['passed']==all(r['checks'].values())
    r['actuation']=rate
    for k in ('speed','effort','travel'):r['checks']['ac_'+k]=rate[k]
    r['failed']=[key for key,v in r['checks'].items()if not v]
    r['passed']=not r['failed']
    return r
from runtime_paths import LIB_SUFFIX

def attach(w,lib=None):
    validate(w.m)
    if lib is None:lib=w.lib.parent/'monitor.so'
    lib=lib.with_suffix(LIB_SUFFIX)
    w.lib=lib;old=w.fn;p=ct.c_void_p
    fn=ct.CDLL(str(lib.resolve())).tracked;fn.argtypes=list(old.argtypes)+[p];fn.restype=ct.c_int
    w.rates=np.zeros(81,dtype=np.float64)
    def call(*args):
        return fn(*args,w.rates.ctypes.data)
    w.fn=call
    return w
