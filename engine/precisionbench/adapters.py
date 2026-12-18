"""Image, language and robot-action adapters. No download, network, or dummy model weights.
The dual-image packet uses the public openpi LIBERO example key layout.
https://github.com/Physical-Intelligence/openpi/blob/main/examples/libero/main.py
The workspace and gripper calibration are explicitly not LIBERO-compatible trajectories.
"""
from __future__ import annotations
from dataclasses import dataclass
from engine.milli_robots.protocol import INTERFACE_VERSION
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
    calibration_type:str=INTERFACE_VERSION
    units:str='m/rad/m'
    task:str='industrial.rj45.port5/v1'
def system(env, wrist):
    from .servo import active_arms
    from engine.milli_robots.signals import interface
    p = env.protocol
    task = env.specification()["task"]
    port = interface(task, env.arm, p, env.action_space, active_arms(env),
                     getattr(env.a, "onboard", None))
    cal = port.calibration
    if wrist != cal["wrist"]:
        raise ValueError("wrist does not match the controlled joints")
    return System(env.arm, p.command, p.hz, tuple(cal["joints"]), wrist,
                  cal["calibration_sha256"], port.version, cal["units"], task)


def describe(env, wrist):
    if env.protocol.observation != "rgb_proprio" or wrist == "both":
        raise ValueError("expected a single arm with RGB and proprioception")
    return system(env, wrist)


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
