"""Camera pose independence under fixture changes and solver isolation while holding a flex cable."""
from . import *
from .adapters import describe
from robot_views import wrist_for
from .ethernet import CAM,nominal
from ethernet.seeds import packet,sha
from ethernet.roll import Cell
import numpy as np,sys
def optics():
    for k in CAM:
        e=make(TASK,ProtocolSpec(cameras=CAM[k]),arm=k)
        id0=describe(e,wrist_for(e));m=e.a.m
        for seed in (77801,880002):
            e.c=nominal(k,'full','jitter',seed);e.a=Cell(e.c)
            b=e.a.m;assert id0==describe(e,wrist_for(e))
            for t in ('cam_bodyid','cam_pos','cam_quat','cam_fovy','cam_intrinsic'):
                np.testing.assert_array_equal(getattr(b,t),getattr(m,t))
            assert np.linalg.norm(m.body('socket').pos-b.body('socket').pos)>1e-5
        e.close();print(k,'fixed sensor extrinsics',id0.calibration_sha256,flush=True)
def paired(k):
    p=ProtocolSpec(observation='rgb_proprio',cameras=CAM[k],start='handoff',command='delta_base',width=192,horizon=2,samples=3)
    e=make(TASK,p,arm=k)
    s=305000+('l5','piper','panda','ac').index(k)
    path='experiments/rj45/'+sys.argv[1]+'-'+k+'.npz'
    def stay(o):return np.r_[np.zeros(6),o['target_gripper']]
    with Harness(e,stay)as h:
        x=h.run(s,save=path)
        pre=packet(e.a)
        for view in CAM[k]:
            e._rgb(view)
            np.testing.assert_array_equal(pre,packet(e.a))
        print(k,'post-contact clean',sha(pre),flush=True)
    print('unrendered',replay(path,False),'rendered',replay(path),flush=True)
if __name__=='__main__':
    optics()
    for arm in sys.argv[2:]:paired(arm)
