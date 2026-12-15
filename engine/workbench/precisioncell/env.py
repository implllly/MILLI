"""Gymnasium interface. RGB and robot sensors are policy inputs. No free cameras."""
import math
import numpy as np
import gymnasium as gym
import mujoco as mj
from .scene import Scene
from .checks import Judge
from .control import Servo,PERIOD
from .programs import TASKS,SPLITS,suite

class PrecisionCell(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':25}
    def __init__(self,task="red_to_square",split="train",index=0,level=1,lang="zh",
                 cameras=('head','right_wrist'),width=320,dt=.0005,render_mode="rgb_array",optics="realtime",spp=8,threads=1):
        if task not in suite(split):raise ValueError(f"{task} is unavailable in {split}")
        if lang not in ('en','zh'):raise ValueError(lang)
        if dt not in (.001,.0005,.00025):raise ValueError(dt)
        if width not in (128,160,224,256,320,448,640):raise ValueError(width)
        if set(cameras)-{'head','right_wrist'} or len(set(cameras))!=len(cameras):raise ValueError(cameras)
        if render_mode not in (None,'rgb_array'):raise ValueError(render_mode)
        self.task=TASKS[task];self.split=split;self.index=index;self.level=level;self.lang=lang
        self.render_mode=render_mode
        self.cameras=tuple(cameras);self.width=width;self.dt=dt
        if optics not in ('realtime','cycles','site') or not (1<=spp<=256 and 1<=threads<=32):raise ValueError((optics,spp,threads))
        self.optics=optics;self.spp=spp;self.threads=threads
        self._renderer=None;self._ended=True
        charset=tuple(sorted(set(''.join(t for b in TASKS.values()for t in b.en+b.zh))))
        d={n:gym.spaces.Box(0,255,(width*3//4,width,3),np.uint8)for n in self.cameras}
        d.update(robot=gym.spaces.Box(-np.inf,np.inf,(26,),np.float32),
                 instruction=gym.spaces.Text(max_length=320,charset=charset))
        self.observation_space=gym.spaces.Dict(d)
        self.action_space=gym.spaces.Box(-1.,1.,(5,),np.float32)
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        self.close()
        opts={} if options is None else dict(options)
        if set(opts)-{'index'}:raise ValueError(opts)
        i=opts.get('index',self.index if seed is None else int(seed))
        self.scene=s=Scene(self.task,self.split,i,self.level)
        self.m=m=s.model(False,self.dt);self.d=d=s.init_data(m)
        self.servo=Servo(m,d)
        self.judge=Judge(s,m,d,self.servo)
        self.instruction=self.task.instruction(self.lang,self.split in ('language','combined'))
        self._ended=False;self.t=0
        return self.observe(),{}
    def observe(self):
        d=self.d
        x=np.concatenate((d.qpos[:8],d.qvel[:8],self.servo.read(),self.servo.target)).astype(np.float32)
        obs={'instruction':self.instruction,'robot':x}
        for c in self.cameras:obs[c]=self.render(c)
        return obs
    def render(self,camera='head'):
        if camera not in ('head','right_wrist'):raise ValueError(camera)
        if self._renderer is None:
            if self.optics=='realtime':
                from .vision import Eyes
                self._renderer=Eyes(self.scene,self.width)
            else:
                from .rays import RayEyes
                self._renderer=RayEyes(self.scene,self.width,self.spp,self.threads,site=self.optics=='site')
        return self._renderer.capture(self.d,camera)
    def step(self,action):
        if self._ended:raise gym.error.ResetNeeded('Call reset before step.')
        self.servo.act(action,self.judge)
        self.t+=1
        terminated=bool(self.judge.done or self.judge.reason)
        truncated=bool(not terminated and self.t>=self.task.horizon)
        self._ended=terminated or truncated
        info=self.judge.report() if self._ended else {}
        return self.observe(),float(self.judge.done),terminated,truncated,info
    def close(self):
        if self._renderer is not None:self._renderer.close();self._renderer=None
        self._ended=True
