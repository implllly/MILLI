"""Common Gymnasium backend for the dual AC-One feeder tasks.
The scorer receives the raw integrator transitions. The policy never receives a pose correction.
"""
from __future__ import annotations
from dataclasses import asdict
import copy
from functools import partial
import gymnasium as gym
from gymnasium import spaces
import mujoco as mj
import numpy as np

from .core import hash_array,snapshot
from .ethernet import aspose,free
from .servo import Servo
from .fixtures import ICSP,USB_C,CATALOG,generate,build,prefix,instruction

class Assembly(gym.Env):
 metadata={'render_modes':['rgb_array'],'render_fps':20}
 def __init__(self,protocol,*,task,arm='ac',precision='full',layout='fixture',variant='nominal'):
    self.protocol=p=protocol.validate()
    if arm!='ac':raise ValueError('This fixture is validated with AC-One only.')
    if p.command=='policy_local':raise ValueError('no private port coordinate commands')
    if p.horizon/p.hz>15.:raise ValueError('episode longer than 15 s')
    if set(p.cameras)-{'head','left_wrist','right_wrist'}:raise ValueError('unmounted camera')
    if p.reward=='privileged_dense'and p.observation!='state':raise ValueError('dense reward requires privileged state')
    self.arm=arm;self.task=task;self.precision=precision;self.layout=layout;self.variant=variant
    if layout.startswith('wp1~'):
        from workpose.design import check_protocol
        check_protocol(layout,arm,task,p)
    self.n=6;self.text=instruction(task,p)
    self.eye=None;self.ended=True;self.cache={};self.last=None;self.c=None
    self._load(self._config(0))
    obs={'instruction':spaces.Text(max_length=320,charset=set(self.text)),'time_s':free(1)}
    if p.has_rgb:
        obs['images']=spaces.Dict({name:spaces.Box(0,255,shape=(p.width*3//4,p.width,3),dtype=np.uint8)for name in p.cameras})
        obs['exposure_s']=free(1)
    if p.observation!='rgb':
        obs.update(q=free(6),dq=free(6),tcp=free(7),gripper=free(1),target_q=free(6),target_gripper=free(1))
    if p.observation=='rgb_proprio':obs['finger_q']=free(2)
    if p.observation=='state':obs.update(plug=free(7),socket=free(7))
    self.observation_space=spaces.Dict(obs)
 def _config(self,seed):return generate(self.task,self.precision,self.layout,self.variant,seed)
 def _load(self,c):
    self.close()
    self.a,self.witness,self.grade=build(self.task,c)
    self.c=c
    self.servo=Servo(self.a,self.protocol)
    self.action_space=self.servo.action_space
    self.render_clone=copy.copy(self.a);self.render_clone.d=mj.MjData(self.a.m)
    self.program=[]
 def sensor_contract(self,wrist):
    tool='narrow-13mm'if self.task==ICSP else 'stock'
    return self.servo.contract(wrist,self.task,tool)
 def specification(self):
    return dict(task=self.task,protocol=asdict(self.protocol),options=dict(arm=self.arm,precision=self.precision,layout=self.layout,variant=self.variant))
 def _advance(self,m,d,nstep):
    k=self.cursor
    if d is not self.a.d or m is not self.a.m:raise AssertionError('wrong simulator')
    if k+nstep>len(self.raw):raise RuntimeError('recorder overflow')
    self.witness.interval(self.raw[k:k+nstep])
    self.cursor+=nstep
 def reset(self,*,seed=None,options=None):
    if self.layout.startswith('fx2~'):
        from workpose.registered import parse
        seed,_=parse(self.layout,seed)
    if self.layout.startswith('wp1~'):
        from workpose.design import check_seed
        seed=check_seed(self.layout,seed)
    super().reset(seed=seed)
    if options:raise ValueError('unsupported per-trial override')
    seed=int(seed if seed is not None else self.np_random.integers(2**30))
    self.ended=True;self.last=None;self.seed_id=seed
    c=self._config(seed)
    if c!=self.c:self._load(c)
    else:self.a.reset()
    p=self.protocol;s=self.a
    self.fault='';self.cache={};self.idx=0;self.cursor=0
    res=round((3. if p.start=='handoff'else 0.)/s.m.opt.timestep)
    self.raw=np.zeros((self.servo.period*p.horizon+res,self.witness.width),float)
    self.relay=prefix(self.task,s,seed,self._advance)if p.start=='handoff'else None
    self.presteps=self.cursor
    self.clock0=s.d.time;self.ended=False
    return self._observe(),{}
 def _capture(self):
    p=self.protocol
    if self.task==ICSP:from throughhole.capture import eye,render
    else:from usbbay.capture import eye,render
    x=self.render_clone;d=x.d
    if self.eye is None:self.eye=eye(x,p.width,p.samples,p.render_threads)
    assert d is not self.a.d and d is not self.servo.k
    d.qpos[:]=self.a.d.qpos;d.qvel[:]=self.a.d.qvel
    mj.mj_forward(x.m,d)
    return {cam:render(x,self.eye,cam)for cam in p.cameras}
 def render(self):
    if not self.cache:raise RuntimeError('no RGB exposure')
    return self.cache[self.protocol.cameras[0]].copy()
 def close(self):
    if self.eye is not None:self.eye.close();self.eye=None
    self.cache={};self.ended=True
 def _observe(self):
    p=self.protocol;x=self.a;d=x.d
    o={'instruction':self.text,'time_s':np.array([d.time-self.clock0])}
    if p.has_rgb:
        if not self.cache or self.idx%p.stride==0:
            self.cache=self._capture();self.stamp=o['time_s'].copy()
        o.update(images=self.cache,exposure_s=self.stamp)
    if p.observation!='rgb':o.update(self.servo.sense(d))
    if p.observation=='rgb_proprio':o['finger_q']=d.qpos[self.servo.jaw]
    if p.observation=='state':
        q=d.qpos[x.j:x.j+7];base=self.servo.base;c=self.c
        target=c.at if self.task==ICSP else c.origin
        o.update(plug=np.r_[q[:3]-base,np.roll(q[3:],-1)],socket=aspose(target*.001-base,c.R))
    if not self.observation_space.contains(o):raise AssertionError({k:getattr(z,'shape',None)for k,z in o.items()})
    return snapshot(o)
 def step(self,action):
    if self.ended:raise RuntimeError('reset is required')
    u=np.array(action,dtype=float,copy=True);s=self.a;p=self.protocol
    try:cmds=self.servo.plan(s.d.ctrl,u)
    except ArithmeticError:self.fault='unreachable_pose';cmds=[]
    for q,n in cmds:
        s.d.ctrl[s.active]=q
        self._advance(s.m,s.d,n)
    self.idx+=1
    term=bool(self.fault);trunc=bool(self.idx>=p.horizon and not term)
    self.ended=term or trunc
    o=self._observe();reward=0.
    if p.reward=='privileged_dense':
        reward=.05*np.exp(-np.linalg.norm(o['plug'][:3]-o['socket'][:3])/.02)
    if self.ended:
        self.last=self._finish()
        reward+=float(self.last['strict'])-float(term)
    return o,float(reward),term,trunc,{}
 def _finish(self):
    s=self.a;r=self.raw[:self.cursor];d=s.d
    out=dict(v='dual-1.0',fault=self.fault,strict=False,feed_lift=False,inserted_and_retained=False,
             elapsed_s=round(d.time-self.clock0,9),prefix_s=round(self.clock0,9),prefix_steps=self.presteps,
             start_part_mm_deg=self.relay,dt=s.m.opt.timestep,ticks=self.cursor,
             end_state=hash_array(np.r_[d.qpos,d.qvel,d.ctrl]),integrator_trace=hash_array(r))
    if self.fault or not self.cursor:return out
    v=self.grade(s,r);out['detail']=v;ch=v['checks']
    out['feed_lift']=bool(ch['carry'])
    if self.task==ICSP:gate=('carry','through_all','complete','tilt','flush','stable','supported','release')
    else:gate=('carry','retained','contacts','depth','alignment','released','stationary')
    out['inserted_and_retained']=all(ch[k]for k in gate)
    out['strict']=bool(v['pass'])
    return out
 def report(self):
    if not self.ended or self.last is None:raise RuntimeError('score is sealed until the episode ends')
    return copy.deepcopy(self.last)
def _assembly(protocol,*,task,arm='ac',**kwargs):
    if task==ICSP and kwargs.get('layout','').startswith('thp1~'):
        from precisionheader.bay import Bay
        return Bay(protocol,task=task,arm=arm,**kwargs)
    if arm!='ac' and kwargs.get('layout','').startswith(('opc1~','opm1~')):
        from openports.bay import Port
        return Port(protocol,task=task,arm=arm,**kwargs)
    return Assembly(protocol,task=task,arm=arm,**kwargs)
def register_fixtures(register):
    for name in CATALOG:register(name,partial(_assembly,task=name))
