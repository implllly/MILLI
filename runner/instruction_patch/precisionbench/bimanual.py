"""Three calibrated on-robot images and 14 measured joint coordinates.
A local integration interface. No model, normalization statistics, or network calls are included.
"""
from .adapters import System,letterbox
from .core import snapshot
import numpy as np

CAMERAS=('head','left_wrist','right_wrist')
ALLOWED=frozenset('images exposure_s time_s q dq tcp gripper target_q target_gripper finger_q instruction subtask'.split())

def dual_contract(env):
    p=env.protocol
    if p.cameras!=CAMERAS or p.observation!='rgb_proprio':
        raise ValueError('expected calibrated head, left and right wrist images with proprioception')
    if not hasattr(env,'servos')or len(env.servos)!=2 or not hasattr(env,'sensor_contract'):
        raise ValueError('requires coordinated bimanual control')
    d=env.sensor_contract('both')
    if len(d.joints)!=16 or d.arm!='ac' or d.wrist!='both':raise ValueError('joint calibration')
    return d
def dual_packet(o,size=224):
    """q[0:6], left total jaw opening, q[6:12], right total jaw opening. Radians and metres."""
    if set(o)-ALLOWED or not {'images','q','gripper','time_s','exposure_s','instruction'}<=set(o):
        raise ValueError('expected a public observation')
    if type(size)!=int or not 32<=size<=1024:raise ValueError('image size')
    im=o['images']
    if set(im)!=set(CAMERAS):raise ValueError('camera names')
    q,g=o['q'],o['gripper']
    if q.shape!=(12,) or g.shape!=(2,):raise ValueError('state dimensions')
    state=np.r_[q[:6],g[0],q[6:],g[1]].astype(np.float32)
    if not np.isfinite(state).all():raise ValueError('finite joints required')
    ts=float(o['time_s'].item());ex=float(o['exposure_s'].item())
    if not 0<=ex<=ts<np.inf:raise ValueError('capture timestamp')
    return snapshot(dict(images={k:letterbox(im[k],size)for k in CAMERAS},state=state,
                         prompt=o.get('subtask',o['instruction']),time_s=ts,exposure_s=ex))
class Bimanual:
    """Interface for an externally supplied calibrated policy. Never guesses angular or gripper units."""
    def __init__(self,live:System,training:System,infer,decode,*,take=1,size=224):
        if not isinstance(live,System)or live!=training or len(live.joints)!=16 or live.wrist!='both':
            raise ValueError('training and live bimanual contracts differ')
        if not callable(infer)or not callable(decode):raise TypeError('need inference and action decoder')
        if type(take)!=int or not 1<=take<=64 or type(size)!=int or not 32<=size<=1024:raise ValueError('chunk or image size')
        self.infer=infer;self.decode=decode;self.take=take;self.size=size
        self.width={'joint':14,'delta_base':14,'delta_tool':14,'pose_base':16}[live.command]
    def act(self,o):
        x=dual_packet(o,self.size)
        output=self.infer(x)
        a=np.asarray(output['actions'])
        if a.ndim!=2 or len(a)<self.take or not np.isfinite(a).all():raise ValueError('action chunk')
        u=np.asarray(self.decode(a[:self.take].copy(),x),dtype=np.float64)
        if u.shape!=(self.take,self.width)or not np.isfinite(u).all():raise ValueError('bimanual decoded shape')
        return u.copy()
