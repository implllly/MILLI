"""Two independent AC-One servos. Neither a fixture axis nor a clip command is exposed."""
from types import SimpleNamespace
from dataclasses import asdict
import hashlib,copy,json
import gymnasium as gym
from gymnasium import spaces
import numpy as np
import mujoco as mj
from .servo import Servo
from .ethernet import free,bound,aspose
from .adapters import System
from .core import snapshot,hash_array

FFC='electronics.ffc.flip_lock/v1'

def decode(u):
    from .servo import public
    return np.r_[public(u[:8]),public(u[8:16])]
def both(servos,ctrl,action):
    # Solve BOTH pose plans before applying either. IK uses separate MjData scratch buffers.
    u,v=np.split(action,2)
    l,r=[servo.plan(ctrl,delta)for servo,delta in zip(servos,(u,v))]
    if len(l)!=len(r)or any(x[1]!=y[1]for x,y in zip(l,r)):raise RuntimeError('servo clocks disagree')
    return [(np.r_[x,y],t)for (x,t),(y,_)in zip(l,r)]
def home(c,survey,seed):
    from flexlock.bench import motions,Policy,parts,raw_input,blend
    p=Policy(**parts('nominal')[1]);rng=np.random.default_rng(np.random.SeedSequence([seed,188,235]))
    for k,v,t in motions(c,p,survey):
        yield raw_input(c,v)
        if k=='align' and t==1.:break
    else:raise RuntimeError('alignment not reached')
    to=v.copy();to[:3]+=rng.uniform([-.40,-.165,-.018],[.31,.165,.22])
    for k,w,t in blend('approach',v,to,.108,p.lag):yield raw_input(c,w)
    for i in range(62):yield raw_input(c,to)
class DualFFC(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':20}
    def __init__(self,protocol,*,arm='ac',layout='fixture',precision='full',variant='nominal'):
        from flexlock.bench import TEXT
        p=self.protocol=protocol.validate()
        if arm!='ac':raise ValueError('requires AC-One with both accessory tools')
        if p.horizon>15*p.hz or p.command=='policy_local':raise ValueError('unsupported FFC protocol')
        if p.reward=='privileged_dense'and p.observation!='state':raise ValueError('no dense reward hints')
        if set(p.cameras)-{'head','left_wrist','right_wrist'}:raise ValueError('must use an onboard camera')
        self.task=FFC;self.arm=arm;self.layout=layout;self.precision=precision;self.variant=variant;self.n=12
        self.text=TEXT[p.language]
        if p.start=='handoff':
            self.text={'en':'The cable is in hand and the actuator is open. Insert fully, close the lock, pull gently to check and withdraw.',
             'zh':'排线已经夹起，翻盖已打开。将排线水平送到底，合盖锁紧，轻拉复查后松手撤离。'}[p.language]
        self.eye=None;self.ended=True;self.cache={};self.last=None
        self._load(self._config(0))
        obs=dict(instruction=spaces.Text(max_length=320,charset=set(self.text)),time_s=free(1))
        if p.has_rgb:
            obs['images']=spaces.Dict({k:spaces.Box(0,255,(p.width*3//4,p.width,3),dtype=np.uint8)for k in p.cameras})
            obs['exposure_s']=free(1)
        if p.observation!='rgb':obs.update(q=free(12),dq=free(12),tcp=free(14),gripper=free(2),target_q=free(12),target_gripper=free(2),finger_q=free(4))
        if p.observation=='state':obs.update(cable=free(7),socket=free(7),lid=free(1),spring_deflection=free(12))
        self.observation_space=spaces.Dict(obs)
    def _config(self,seed):
        from flexlock.bench import design
        return design(seed,self.layout,self.precision,self.variant)
    def _load(self,c):
        from flexlock.bench import Survey,Cell,Watch
        self.close()
        self.c=c;s=self.a=(Cell if self.layout=='pilot' else Survey)(c);m=s.m
        self.witness=Watch(s)
        self.servos=[Servo(SimpleNamespace(m=m,a=i,tip=side+'_tcp',d=s.d),self.protocol) for i,side in [(0,'left'),(8,'right')]]
        self.period=self.servos[0].period
        self.action_space=bound(np.concatenate([g.action_space.low for g in self.servos]),np.concatenate([g.action_space.high for g in self.servos]))
        self.clone=copy.copy(s);self.clone.d=mj.MjData(m)
    def sensor_contract(self,wrist='both'):
        from flexlock.bench import TOOLS,CAM_TAG
        if wrist not in ('both','left_wrist','right_wrist'):raise ValueError('dual contract')
        systems=[x.contract(wrist,self.task,TOOLS)for x in self.servos]
        c=self.c
        data=[systems[0].calibration_sha256,systems[1].calibration_sha256,c.spread,c.back,c.side,c.other,c.hl,c.hr,c.saddle,c.rubber,c.impedance,c.mu]
        sha=hashlib.sha256(json.dumps(data).encode()).hexdigest()
        return System('ac',self.protocol.command,self.protocol.hz,systems[0].joints+systems[1].joints,wrist,sha,CAM_TAG,
                      'left then right, '+systems[0].units,self.task)
    def specification(self):
        return dict(task=FFC,protocol=asdict(self.protocol),options=dict(arm=self.arm,precision=self.precision,layout=self.layout,variant=self.variant))
    def _advance(self,u,n):
        d=self.a.d;m=self.a.m
        if n<1 or self.cursor+n>len(self.raw):raise RuntimeError('observer overflow')
        if u.shape!=(16,)or not np.all((u>=m.actuator_ctrlrange[:,0])&(u<=m.actuator_ctrlrange[:,1])):raise ValueError('motor range')
        d.ctrl[:]=u
        self.witness.interval(self.raw[self.cursor:self.cursor+n])
        self.cursor+=n
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        if options:raise ValueError('unsupported options')
        seed=int(self.np_random.integers(2**30))if seed is None else int(seed)
        self.ended=True;self.last=None;c=self._config(seed);p=self.protocol
        if self.c!=c:self._load(c)
        else:self.a.reset()
        self.idx=0;self.cursor=0;self.fault='';self.cache={}
        dt=self.a.m.opt.timestep
        self.raw=np.zeros((self.period*p.horizon+(round(3.45/dt)if p.start=='handoff'else 0),52),dtype=np.float64)
        if p.start=='handoff':
            n=round(.001/dt)
            for u in home(c,self.layout!='pilot',seed):self._advance(u,n)
        self.presteps=self.cursor;self.t0=self.a.d.time
        self.start_pose=self.a.pose()[0].tolist()
        self.ended=False
        return self._observe(),{}
    def _observe(self):
        p=self.protocol;s=self.a;d=s.d;o=dict(instruction=self.text,time_s=np.array([d.time-self.t0]))
        if p.has_rgb:
            if not self.cache or self.idx%p.stride==0:
                self.cache=self._capture();self.stamp=o['time_s'].copy()
            o.update(images=self.cache,exposure_s=self.stamp)
        if p.observation!='rgb':
            l,r=[g.sense(d)for g in self.servos]
            o.update({k:np.concatenate([l[k],r[k]])for k in l})
            o['finger_q']=d.qpos[[6,7,14,15]]
        if p.observation=='state':
            q=d.qpos[s.index:s.index+7];base=self.servos[0].base
            springs=np.zeros(12)
            for i in range(12):
                if i!=s.c.missing:springs[i]=d.joint(f'deflect{i:02}').qpos[0]
            o.update(cable=np.r_[q[:3]-base,np.roll(q[3:],-1)],socket=aspose(s.c.at*.001-base,s.R),
                lid=d.joint('swing').qpos.copy(),spring_deflection=springs)
        if not self.observation_space.contains(o):raise RuntimeError('observation schema')
        return snapshot(o)
    def _capture(self):
        from flexlock.capture import View
        p=self.protocol;s=self.clone;d=s.d
        if self.eye is None:self.eye=View(s,p.width,p.samples,p.render_threads)
        assert d is not self.a.d and all(d is not g.k for g in self.servos)
        d.qpos[:]=self.a.d.qpos;d.qvel[:]=self.a.d.qvel;d.time=self.a.d.time;mj.mj_forward(s.m,d)
        return {k:self.eye.get(k)for k in p.cameras}
    def render(self):
        if not self.cache:raise RuntimeError('no RGB exposure')
        return self.cache[self.protocol.cameras[0]].copy()
    def close(self):
        if self.eye is not None:self.eye.close();self.eye=None
        self.cache={};self.ended=True
    def step(self,action):
        if self.ended:raise RuntimeError('episode ended')
        u=np.array(action,dtype=np.float64,copy=True)
        if not self.action_space.contains(u) or not np.isfinite(u).all():raise ValueError('bimanual action')
        try:cmd=both(self.servos,self.a.d.ctrl,u)
        except ArithmeticError:cmd=[];self.fault='unreachable_pose'
        for q,n in cmd:self._advance(q,n)
        self.idx+=1;p=self.protocol
        term=bool(self.fault);trunc=self.idx>=p.horizon and not term
        self.ended=term or trunc;obs=self._observe();v=0.
        if p.reward=='privileged_dense':v=.05*np.exp(-np.linalg.norm(obs['socket'][:3]-obs['cable'][:3])/.008)
        if self.ended:
            self.last=self._finish();v+=float(self.last['strict'])-float(term)
        return obs,float(v),term,trunc,{}
    def _finish(self):
        from flexlock.bench import release_tests
        raw=self.raw[:self.cursor];d=self.a.d
        out=dict(v='ffc-1.0',strict=False,fault=self.fault,inserted_and_retained=False,feed_lift=False,
            elapsed_s=round(d.time-self.t0,9),prefix_s=round(self.t0,9),prefix_steps=self.presteps,
            start_part_mm=self.start_pose,dt=self.a.m.opt.timestep,ticks=self.cursor,
            end_state=hash_array(np.r_[d.qpos,d.qvel,d.ctrl]),integrator_trace=hash_array(raw))
        if self.fault or not len(raw):return out
        detail=release_tests(self.witness,raw);ch=detail['checks']
        out.update(detail=detail,strict=bool(detail['passed']),feed_lift=bool(ch['carry']),
            inserted_and_retained=all(ch[k]for k in ('depth','locked','correct','release','stable','loaded_proof')))
        return out
    def report(self):
        if not self.ended or self.last is None:raise RuntimeError('score is sealed until episode ends')
        return copy.deepcopy(self.last)
