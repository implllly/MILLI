"""Method-agnostic, step-synchronous, single-process rollout harness.
The runner routes observations and action sequences. No motion, reward or scene code lives here.
"""
from __future__ import annotations
from dataclasses import dataclass,asdict
import json,hashlib,time
from pathlib import Path
from typing import Protocol
import numpy as np

@dataclass(frozen=True)
class ProtocolSpec:
    """Observation rights and control conventions are orthogonal except for privileged frames."""
    observation:str='rgb_proprio'
    command:str='delta_base'
    start:str='feed'
    cameras:tuple=('head',)
    width:int=320
    stride:int=1
    samples:int=4
    render_threads:int=3
    language:str='zh'
    hz:int=20
    horizon:int=130
    maximum_chunk:int=12
    reward:str='sparse'
    def validate(self):
        if self.observation not in ('rgb','rgb_proprio','proprio','state'):raise ValueError('observation')
        if self.command not in ('delta_base','delta_tool','pose_base','joint','policy_local'):raise ValueError('command')
        if self.start not in ('feed','handoff'):raise ValueError('start')
        if self.language not in ('zh','en'):raise ValueError('language')
        if self.reward not in ('sparse','privileged_dense'):raise ValueError('reward')
        if self.command=='policy_local'and (self.observation!='state'or self.start!='handoff' or self.hz!=20):
            raise ValueError('The demonstration actor uses a privileged port basis at the handoff only.')
        sizes=(self.maximum_chunk,self.horizon,self.hz,self.width,self.samples,self.stride,self.render_threads)
        if any(type(z)is not int for z in sizes):raise ValueError('integer protocol fields')
        if self.hz not in (5,10,20,25,40,50,100,200,400,500,800,1000):raise ValueError('frequency')
        if not 1<=self.maximum_chunk<=64 or not 1<=self.horizon<=max(1000,self.hz*15):raise ValueError('duration')
        if self.has_rgb:
            if not self.cameras or len(set(self.cameras))!=len(self.cameras):raise ValueError('camera list')
            if self.width%16 or self.width<64 or self.width>2048:raise ValueError('width')
            if self.samples<1 or not 1<=self.stride<=self.horizon or self.render_threads<1:raise ValueError('rendering')
        elif self.cameras:raise ValueError('non-visual runs must set cameras=()')
        return self
    @property
    def has_rgb(self):return self.observation in ('rgb','rgb_proprio')

class Policy(Protocol):
    def act(self,observation:dict):...
class Backend(Protocol):
    protocol:ProtocolSpec
    action_space:object
    def reset(self,*,seed:int)->tuple[dict,dict]:...
    def step(self,action:np.ndarray)->tuple[dict,float,bool,bool,dict]:...
    def report(self)->dict:...
    def specification(self)->dict:...
    def close(self)->None:...
TASKS={}
def register(key,factory):
    if not key or key in TASKS or not callable(factory):raise ValueError('duplicate or invalid task')
    TASKS[key]=factory
def make(task,protocol,**kwargs):
    return TASKS[task](protocol.validate(),**kwargs)
def hash_array(a):
    z=np.ascontiguousarray(a)
    x=hashlib.sha256(str((z.shape,z.dtype.str)).encode())
    x.update(z.tobytes())
    return x.hexdigest()
def snapshot(x):
    """No alias to simulator arrays. The copy remains harmless even if its flags are changed."""
    if isinstance(x,np.ndarray):
        a=x.copy();a.setflags(write=False);return a
    if isinstance(x,dict):return {k:snapshot(v)for k,v in x.items()}
    if isinstance(x,tuple):return tuple(snapshot(v)for v in x)
    if type(x) in (str,int,float,bool,type(None)):return x
    raise TypeError(type(x))
def fingerprint(x):
    def conv(v):
        if isinstance(v,np.ndarray):return hash_array(v)
        if isinstance(v,dict):return {k:conv(t)for k,t in v.items()}
        if isinstance(v,tuple):return tuple(map(conv,v))
        return v
    return hashlib.sha256(json.dumps(conv(x),sort_keys=True,allow_nan=False).encode()).hexdigest()
def call(p,o):return getattr(p,'act',p)(snapshot(o))

@dataclass(frozen=True)
class Invoke:
    """An agent can select a named policy and a short instruction, without simulator access."""
    name:str
    instruction:str
    execute:int=1

class Harness:
    def __init__(self,env:Backend,policy:Policy,skills=None):
        self.env=env;self.policy=policy;self.skills=dict(skills or {})
    def reset(self,seed):
        self.steps=0;self.inferences=[];self.queue=[];self.events=[];self.actlog=[]
        self.hashes=[];self.rewards=[];self.seed=int(seed);self.done=False;self.current=None
        self.tag='direct'
        for p in [self.policy,*self.skills.values()]:
            if hasattr(p,'reset'):p.reset()
        obs,_=self.env.reset(seed=self.seed)
        self.current=snapshot(obs);self.hashes.append(fingerprint(obs))
        return snapshot(obs)
    def predict(self):
        length=self.env.protocol.maximum_chunk
        obs=self.current
        t=time.monotonic()
        result=call(self.policy,obs)
        request=None
        if isinstance(result,Invoke):
            request=result
            if request.name not in self.skills:raise ValueError('unknown policy')
            if type(request.execute)is not int or not 1<=request.execute<=length:raise ValueError('requested horizon')
            if not isinstance(request.instruction,str)or not 0<len(request.instruction)<=768:raise ValueError('subtask')
            obs={**obs,'subtask':request.instruction}
            result=call(self.skills[request.name],obs)
            if isinstance(result,Invoke):raise ValueError('recursive dispatch')
        u=np.asarray(result,dtype=np.float64)
        if u.ndim==1:u=u[None]
        if u.ndim!=2 or u.shape[1:]!=self.env.action_space.shape:raise ValueError('action shape')
        if not len(u) or len(u)>length:raise ValueError('oversized action chunk')
        if not np.all(np.isfinite(u)):raise ValueError('nonfinite action')
        if not all(self.env.action_space.contains(a) for a in u):raise ValueError('invalid action')
        if request:
            if request.execute>len(u):raise ValueError('missing actions')
            u=u[:request.execute]
        elapsed=(time.monotonic()-t)*1000.
        self.inferences.append(float(elapsed));self.queue.extend(x.copy() for x in u)
        self.tag=request.name if request else 'direct'
        self.events.append(dict(tick=self.steps,planned=len(u),policy=self.tag,ms=elapsed,hash=self.hashes[-1],
                                request=asdict(request)if request else None))
    def tick(self):
        if self.current is None or self.done:raise RuntimeError('inactive episode')
        if not self.queue:self.predict()
        u=self.queue.pop(0)
        o,r,term,trunc,_=self.env.step(u)
        self.current=snapshot(o);self.rewards.append(float(r));self.actlog.append(u.copy())
        self.steps+=1;self.hashes.append(fingerprint(o));self.done=bool(term or trunc)
        return snapshot(o),float(r),bool(term),bool(trunc)
    def run(self,seed,save=None):
        t=time.monotonic()
        self.reset(seed)
        while not self.done:self.tick()
        c=self.env.report();a=np.stack(self.actlog)
        info=dict(seed=self.seed,config=self.env.specification(),steps=self.steps,queries=len(self.events),
             sim_wall_s=time.monotonic()-t,policy_ms_median=float(np.median(self.inferences)),
             policy_ms_p95=float(np.percentile(self.inferences,95)),action_sha256=hash_array(a),
             observation_chain=fingerprint(tuple(self.hashes)),metrics=c)
        if save is not None:
            with Path(save).open('xb')as f:
                np.savez_compressed(f,actions=a,rewards=np.array(self.rewards),observations=np.array(self.hashes),
                         events=json.dumps(self.events,allow_nan=False),report=json.dumps(info,allow_nan=False))
        return info
    def __enter__(self):return self
    def __exit__(self,*exc):self.env.close()

def replay(path,render=True):
    """Fresh physics replay verifies actions, every proprioceptive observation and all task fields.
    A non-rendered replay of a visual run is explicitly reported as physical replay only.
    """
    with np.load(path,allow_pickle=False)as z:
        q=json.loads(str(z['report']));inputs=z['actions'];hashes=list(z['observations']);rewards=z['rewards']
    if hash_array(inputs)!=q['action_sha256'] or len(inputs)!=q['steps']:raise ValueError('corrupted actions')
    if len(hashes)!=len(inputs)+1 or fingerprint(tuple(map(str,hashes)))!=q['observation_chain']:raise ValueError('corrupted observations')
    spec=q['config'];p=dict(spec['protocol']);p['cameras']=tuple(p['cameras'])
    img=p['observation'] in ('rgb','rgb_proprio')
    if img and not render:p.update(cameras=(),observation='proprio')
    e=make(spec['task'],ProtocolSpec(**p),**spec['options'])
    try:
        o,_=e.reset(seed=q['seed'])
        if (render or not img)and fingerprint(o)!=hashes[0]:raise AssertionError('initial observation')
        for i,u in enumerate(inputs):
            o,r,t,tr,_=e.step(u)
            if r!=rewards[i]or bool(t or tr)!=(i+1==len(inputs)):raise AssertionError(('step',i))
            if (render or not img)and fingerprint(o)!=hashes[i+1]:raise AssertionError(('observation',i+1))
        if e.report()!=q['metrics']:raise AssertionError('physics metrics')
        return dict(physics=True,observations=bool(render or not img),steps=len(inputs))
    finally:e.close()
