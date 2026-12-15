"""On Grus. No actuator is attached to the loose screw or the loose hex key."""
from runtime_paths import native_name
from pathlib import Path
import ctypes as ct, hashlib,json
import mujoco as mj
import numpy as np
from metrology.acone import limits
from free229 import new_cell,IPA,angle_z,label
ROOT=Path('experiments/fastener')
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
read=lambda p:json.loads(Path(p).read_text())
def save(p,v):
    with Path(p).open('x')as f:json.dump(v,f,allow_nan=False,indent=2)
def state(d):return np.r_[d.time,d.qpos,d.qvel,d.ctrl,d.qacc_warmstart]
def load(d,x):
    assert x.shape==(71,)
    d.time=x[0];d.qpos[:]=x[1:23];d.qvel[:]=x[23:43];d.ctrl[:]=x[43:51];d.qacc_warmstart[:]=x[51:]
def model(idx):
    p=IPA/f'{idx:03}.npz';r=read(IPA/'done.json')['cases'][idx]
    assert r['scene']==834700000+idx and r['cleared'] and r['name']==p.name and r['file']==sha(p)
    with np.load(p,allow_pickle=False)as f:
        z={k:f[k] for k in ('fixture','feed','at','ctrl','qpos','qvel','warm','clearance','friction','cap','tip','axis')}
    m,d=new_cell(z);m.opt.timestep=.000125
    assert m.nq==22 and m.nv==20 and m.nu==8 and m.neq==m.ntendon==0
    assert not m.body_gravcomp[m.body('screw').id]and not m.body_gravcomp[m.body('L_key').id]
    assert np.array_equal(m.actuator_trnid[:,0],np.arange(8))
    assert np.all(m.jnt_range[:8,0]>=limits()[0,8:])and np.all(m.jnt_range[:8,1]<=limits()[1,8:])
    return m,d
class Native:
    width=64
    def __init__(self,m):
        self.m=m;self.mem=np.zeros(44)
        self.ids=np.array([m.body(k).id for k in ('screw','L_key','key_holder','fixture','feed')],np.int32)
        tags=('other','tool','holder','jaw1','jaw2','socket','floor','root','tooth','thread','wall','land','feed')
        self.tag=np.array([tags.index(k)for k in label(m)],np.int32)
        self.tag[m.geom_bodyid==self.ids[4]]=12
        assert all(j in self.tag for j in range(1,13))
        self.fn=ct.CDLL(str((ROOT/native_name('measure')).resolve())).observe_key
        self.fn.argtypes=[ct.c_void_p]*4+[ct.c_int,ct.c_int,ct.c_void_p,ct.c_void_p]
        self.fn.restype=ct.c_int
    def reset(self,d):
        self.mem.fill(0.)
        mj.mj_fwdPosition(self.m,d)
        self.mem[:2]=d.time,angle_z(d.xmat[self.ids[0]].reshape(3,3))
    def measure(self,d,r):
        assert len(r)>0 and r.dtype==np.float64 and r.flags.c_contiguous and r.flags.writeable and r.shape==(len(r),64)
        assert not d.qfrc_applied.any() and not d.xfrc_applied.any()
        code=self.fn(self.m._address,d._address,self.ids.ctypes.data,self.tag.ctypes.data,len(r),64,r.ctypes.data,self.mem.ctypes.data)
        if code or d.warning.number.any():raise ArithmeticError((code,d.time,d.warning.number))
    def summary(self):
        x=self.mem;lo,hi,vel,effort=limits()[:,8:]
        assert x[3]>0 and np.isfinite(x).all()
        return dict(ticks=int(x[3]),qvel=x[4:12].tolist(),velocity_tick=x[12:20].astype(int).tolist(),
             effort=x[20:28].tolist(),effort_tick=x[28:36].astype(int).tolist(),travel=x[36:44].tolist(),
             speed_ratio=float((x[4:12]/vel).max()),effort_ratio=float((x[20:28]/effort).max()),
             travel_excess=float(max(x[36:44])))
