"""Image, language and robot-action adapters. No download, network, or dummy model weights.
The dual-image packet uses the public openpi LIBERO example key layout.
https://github.com/Physical-Intelligence/openpi/blob/main/examples/libero/main.py
The workspace and gripper calibration are explicitly not LIBERO-compatible trajectories.
"""
from __future__ import annotations
from dataclasses import dataclass,asdict
import hashlib,json
import numpy as np
from scipy.spatial.transform import Rotation as R
from PIL import Image,ImageOps
from .core import Invoke

@dataclass(frozen=True)
class System:
    arm:str
    command:str
    rate:int
    joints:tuple
    wrist:str
    calibration_sha256:str
    calibration_type:str='rj-body-v1'
    units:str='m/rad/m'
    task:str='industrial.rj45.port5/v1'
def describe(env,wrist):
    """Hash the arm, sensor registration, unit conventions and joint order, never the target pose."""
    if hasattr(env,'servos') and len(env.servos)>1:raise ValueError('use bimanual.dual_contract for coordinated arms')
    from robot_views import AC_VIEWS, wrist_for
    if env.protocol.observation!='rgb_proprio':raise ValueError('expected state and RGB images')
    if wrist != wrist_for(env):raise ValueError('wrist does not match the controlled joints')
    views = env.protocol.cameras
    if set(views) != {'head',wrist} and not (env.arm=='ac' and views==AC_VIEWS):
        raise ValueError('expected the mounted camera rig or a legacy active pair')
    if env.protocol.command=='policy_local':raise ValueError('privileged control not supported')
    if hasattr(env,'sensor_contract'):return env.sensor_contract(wrist)
    m=env.a.m;n=env.n
    names=tuple(m.joint(i).name for i in range(n+2))
    val={'robot':env.arm,'rate':env.protocol.hz,'command':env.protocol.command,
         'joints':names,'limits':m.jnt_range[:n+2].tolist(),'axes':m.jnt_axis[:n+2].tolist(),
         'jaw_sign':env.a.r.spec.sign,'tcp':list(env.a.r.spec.tcp),'orientation':env.a.r.fixed.tolist(),
         'camera_order':list(env.protocol.cameras),'width':env.protocol.width,
         'sensors':[dict(link=m.body(int(m.cam_bodyid[i])).name,pos=m.cam_pos[i].tolist(),quat=m.cam_quat[i].tolist(),
                      fovy=float(m.cam_fovy[i]),intrinsic=m.cam_intrinsic[i].tolist(),size=m.cam_sensorsize[i].tolist())
                      for i in [m.camera(k).id for k in views]]}
    if env.arm=='ac':
        from ethernet.export import CAMERAS
        if 'left_wrist' in views:
            from ac_compare.front import optics
            val['intrinsics']={k: v for k, v in optics().items() if k in views}
        else:val['intrinsics']=CAMERAS
    # This represents a fixed mast. Never infer hardware compatibility from a matching joint count.
    digest=hashlib.sha256(json.dumps(val,sort_keys=True).encode()).hexdigest()
    units={'delta_base':'m/rad/m','delta_tool':'m/rad/m','joint':'rad/m','pose_base':'m/xyzw/m'}[env.protocol.command]
    return System(env.arm,env.protocol.command,env.protocol.hz,names,wrist,digest,units=units,task=env.specification()['task'])
def letterbox(im,size):
    if type(im)!=np.ndarray or im.ndim!=3 or im.shape[2]!=3 or im.dtype!=np.uint8:raise ValueError('RGB uint8 required')
    p=ImageOps.pad(Image.fromarray(im),(size,size),method=Image.Resampling.LANCZOS,color=(0,0,0),centering=(.5,.5))
    return np.asarray(p).copy()
def packet(obs,wrist,size=224):
    if 'actor_input'in obs or 'socket'in obs:raise ValueError('privileged state')
    tcp=obs['tcp']
    state=np.r_[tcp[:3],R.from_quat(tcp[3:]).as_rotvec(),obs['finger_q']].astype(np.float32)
    if state.shape!=(8,):raise ValueError('packing requires physical jaw coordinates')
    prompt=obs.get('subtask',obs['instruction'])
    # The camera frames already have image row zero at the top. No MuJoCo framebuffer inversion.
    return {'observation/image':letterbox(obs['images']['head'],size),
         'observation/wrist_image':letterbox(obs['images'][wrist],size),'observation/state':state,'prompt':prompt}
class TwoView:
    """A supplied local callable handles inference. A decoder is required to declare its action units."""
    def __init__(self,live:System,training:System,infer,decode,*,take=1,size=224):
        if live!=training:raise ValueError('model and target robot contracts differ')
        if not callable(infer)or not callable(decode):raise TypeError('pass inference and decode callables')
        if not 1<=take<=64 or not 32<=size<=1024:raise ValueError('chunk or size')
        self.infer=infer;self.decode=decode;self.take=take;self.size=size;self.spec=training
    def act(self,obs):
        element=packet(obs,self.spec.wrist,self.size)
        result=self.infer(element)
        a=np.asarray(result['actions'])
        if a.ndim!=2 or len(a)<self.take or not np.isfinite(a).all():raise ValueError('bad chunk')
        return np.asarray(self.decode(a[:self.take].copy(),obs),dtype=np.float64)
class VisualLoop:
    """For a planner or learned locator that uses real onboard RGB. No ground-truth helper."""
    def __init__(self,perceive,control):
        self.perceive=perceive;self.control=control
    def act(self,o):
        if 'images'not in o or 'plug'in o:raise ValueError('requires a visual contract')
        return self.control(self.perceive(o['images'],o.get('subtask',o['instruction'])),o)
class Route:
    """The planner chooses one registered policy and its subgoal. It has no evaluator callback."""
    def __init__(self,planner):self.plan=planner
    def act(self,obs):
        choice=self.plan(obs)
        if set(choice)!={'name','instruction','execute'}:raise ValueError('invalid planner output')
        return Invoke(**choice)
