"""Shared AC-One interface for workcells with two independently commanded hands."""
from dataclasses import asdict
from types import SimpleNamespace
import copy,json,hashlib
import gymnasium as gym
import mujoco as mj
import numpy as np
from gymnasium import spaces
from .servo import Servo,public
from .ethernet import free,bound
from .core import snapshot,hash_array
from .adapters import System

def decode(ctrl):
    return np.r_[public(ctrl[:8]),public(ctrl[8:16])]
def both(servos,ctrl,action):
    # A failed plan must leave the other arm untouched.
    u,v=np.split(action,2)
    l,r=[servo.plan(ctrl,delta)for servo,delta in zip(servos,(u,v))]
    if len(l)!=len(r)or any(x[1]!=y[1]for x,y in zip(l,r)):raise RuntimeError('servo clocks disagree')
    return [(np.r_[x,y],t)for (x,t),(y,_)in zip(l,r)]
class Coordinated(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':20}
    def __init__(self,protocol,*,arm='ac',layout='fixture',precision='full',variant='nominal'):
        p=self.protocol=protocol.validate()
        if arm!='ac' or p.command=='policy_local' or p.horizon>p.hz*15:raise ValueError('dual AC-One protocol')
        if p.reward=='privileged_dense'and p.observation!='state':raise ValueError('privileged reward')
        if set(p.cameras)-{'head','left_wrist','right_wrist'}:raise ValueError('only installed cameras')
        self.arm=arm;self.layout=layout;self.precision=precision;self.variant=variant
        self.text=self.language(p.start,p.language)
        self.eye=None;self.ended=True;self.last=None;self.cache={}
        self._load(self.design(0))
        obs=dict(instruction=spaces.Text(max_length=320,charset=set(self.text)),time_s=free(1))
        if p.has_rgb:
            obs['images']=spaces.Dict({k:spaces.Box(0,255,(p.width*3//4,p.width,3),dtype=np.uint8)for k in p.cameras})
            obs['exposure_s']=free(1)
        if p.observation!='rgb':
            obs.update(q=free(12),dq=free(12),tcp=free(14),gripper=free(2),target_q=free(12),target_gripper=free(2),finger_q=free(4))
        if p.observation=='state':
            add=self.state_space()
            if set(add)&set(obs):raise ValueError('duplicate sensor')
            obs.update(add)
        self.observation_space=spaces.Dict(obs)
    def _load(self,c):
        self.close()
        self.c=c;self.a,self.witness=self.assemble(c)
        s=self.a;m=s.m
        assert m.nu==16 and not m.neq
        self.servos=[Servo(SimpleNamespace(m=m,a=j,tip=side+'_tcp',d=s.d),self.protocol)
            for j,side in [(0,'left'),(8,'right')]]
        self.period=self.servos[0].period
        self.action_space=bound(*[np.concatenate([getattr(g.action_space,k)for g in self.servos])for k in ('low','high')])
        self.clone=copy.copy(s);self.clone.d=mj.MjData(m)
    def specification(self):
        return dict(task=self.task,protocol=asdict(self.protocol),options=dict(arm=self.arm,precision=self.precision,layout=self.layout,variant=self.variant))
    def sensor_contract(self,wrist='both'):
        if wrist not in ('both','left_wrist','right_wrist'):raise ValueError('dual camera')
        name,signature,tag=self.tools()
        systems=[g.contract(wrist,self.task,name)for g in self.servos]
        sig=dict(pair=[x.calibration_sha256 for x in systems],tool=signature,camera=tag)
        digest=hashlib.sha256(json.dumps(sig,sort_keys=True).encode()).hexdigest()
        return System('ac',self.protocol.command,self.protocol.hz,systems[0].joints+systems[1].joints,wrist,digest,tag,
                      'left then right, '+systems[0].units,self.task)
    def _apply(self,q,n):
        d=self.a.d;m=self.a.m;step=self.block
        if n<1 or self.cursor+n>len(self.raw):raise RuntimeError('observer capacity')
        if q.shape!=(16,)or not np.all((q>=m.actuator_ctrlrange[:,0])&(q<=m.actuator_ctrlrange[:,1])):raise ValueError('motor limits')
        d.ctrl[:]=q
        while n>0:
            size=min(step,n);z=self.raw[self.cursor:self.cursor+size]
            self.witness.advance(d,z)
            self.cursor+=size;n-=size
            self.fault=self.cutoff(z)
            if self.fault:break
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        if options:raise ValueError('unsupported options')
        seed=int(self.np_random.integers(2**30))if seed is None else int(seed)
        self.ended=True;self.last=None;c=self.design(seed);p=self.protocol
        if self.c!=c:self._load(c)
        else:self.a.reset()
        self.idx=0;self.cursor=0;self.fault='';self.cache={}
        dt=self.a.m.opt.timestep
        self.block=max(1,round(.001/dt))
        prefix=self.prepare(seed) if p.start=='handoff' else None
        pre=0 if prefix is None else len(prefix)*self.block
        self.raw=np.empty((self.period*p.horizon+pre,self.witness.width),np.float64)
        if prefix is not None:
            if abs(dt*self.block-.001)>1.e-10:raise ValueError('prefix frequency')
            for q in prefix:
                self._apply(q,self.block)
                if self.fault:break
            self.fault=self.fault or self.verify_prefix(self.raw[:self.cursor])
            if self.fault:self.fault='prefix_'+self.fault
        self.presteps=self.cursor;self.t0=self.a.d.time
        self.start_pose=self.start_info()
        self.ended=False
        return self._observe(),{}
    def _capture(self):
        p=self.protocol;t=self.clone;d=t.d;s=self.a.d
        if self.eye is None:self.eye=self.view(t,p.width,p.samples,p.render_threads)
        assert d is not s and all(d is not g.k for g in self.servos)
        d.qpos[:]=s.qpos;d.qvel[:]=s.qvel;d.ctrl[:]=s.ctrl;d.time=s.time;mj.mj_forward(t.m,d)
        return {k:self.eye.get(k)for k in p.cameras}
    def _observe(self):
        p=self.protocol;d=self.a.d;o=dict(instruction=self.text,time_s=np.array([d.time-self.t0]))
        if p.has_rgb:
            if not self.cache or self.idx%p.stride==0:
                self.cache=self._capture();self.stamp=o['time_s'].copy()
            o.update(images=self.cache,exposure_s=self.stamp)
        if p.observation!='rgb':
            l,r=[g.sense(d)for g in self.servos]
            o.update({k:np.concatenate([l[k],r[k]])for k in l})
            o['finger_q']=d.qpos[[6,7,14,15]]
        if p.observation=='state':o.update(self.state_data())
        if not self.observation_space.contains(o):raise RuntimeError('sensor schema')
        return snapshot(o)
    def render(self):
        if not self.cache:raise RuntimeError('no RGB exposure')
        return self.cache[self.protocol.cameras[0]].copy()
    def close(self):
        if self.eye is not None:self.eye.close();self.eye=None
        self.cache={};self.ended=True
    def step(self,action):
        if self.ended:raise RuntimeError('episode ended')
        u=np.array(action,dtype=np.float64,copy=True)
        if not self.action_space.contains(u)or not np.isfinite(u).all():raise ValueError('bimanual action')
        if not self.fault:
            try:steps=both(self.servos,self.a.d.ctrl,u)
            except ArithmeticError:steps=[];self.fault='unreachable_pose'
            for q,n in steps:
                self._apply(q,n)
                if self.fault:break
        self.idx+=1
        term=bool(self.fault);trunc=self.idx>=self.protocol.horizon and not term
        self.ended=term or trunc
        obs=self._observe();v=self.dense(obs)if self.protocol.reward=='privileged_dense' else 0.
        if self.ended:
            self.last=self._finish()
            v+=float(self.last['strict'])-float(term)
        return obs,float(v),term,trunc,{}
    def _finish(self):
        raw=self.raw[:self.cursor];d=self.a.d
        out=dict(v=self.version,strict=False,fault=self.fault,
            elapsed_s=round(d.time-self.t0,9),prefix_s=round(self.t0,9),prefix_steps=self.presteps,
            start_part_mm=self.start_pose,dt=self.a.m.opt.timestep,ticks=self.cursor,
            end_state=hash_array(np.r_[d.qpos,d.qvel,d.ctrl]),integrator_trace=hash_array(raw))
        if len(raw):
            detail=self.grade(raw)
            out.update(detail=detail,strict=not self.fault and bool(detail['passed']))
        return out
    def report(self):
        if not self.ended or self.last is None:raise RuntimeError('score is sealed until episode ends')
        return copy.deepcopy(self.last)
