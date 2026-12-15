"""AC-One M3 pregrasp insertion. Policy has 3 Cartesian increments, 50 Hz.
A common mechanical release macro is triggered only by the commanded final z.
No access to true alignment or depth is used to trigger the release.
"""
import gymnasium as gym
from gymnasium import spaces
import numpy as np
from .cell import Cell, CENTER, PLATE, LENGTH, HEAD
SCALE=np.array([.00055,.00055,.00065])
def scenario(seed, bias=.00015, spread=.006):
    r=np.random.default_rng(seed)
    def disc(radius):
        t=r.uniform(0,2*np.pi)
        return radius*np.sqrt(r.random())*np.array([np.cos(t), np.sin(t)])
    return dict(delta=np.r_[disc(spread),r.uniform(.003,.006)],
                target=CENTER+np.r_[disc(.01),0.],
                offset=r.uniform(-.0001,.0001,2),friction=r.uniform(.8,1.25),
                bias=disc(bias))

class Insertion(gym.Env):
    def __init__(self, clearance=.00035, bias=.00015, spread=.006, horizon=125,
                 reward='dense',visual=False,dt=.001,fingers="pad",**opts):
        self.cell=c=Cell(clearance=clearance,visual=visual,dt=dt,fingers=fingers,**opts)
        self.dt=dt
        self.substeps=round(.020/dt)
        self.clearance,self.bias,self.spread=clearance,bias,spread
        self.horizon,self.mode=horizon,reward
        self.action_space=spaces.Box(-1.,1.,(3,),np.float32)
        self.observation_space=spaces.Box(-20.,20.,(15,),np.float32)
        self.arm=c.arm
        self.d=c.d
        self.sid=c.sid
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        self.seed_id=int(seed if seed is not None else self.np_random.integers(2**29,2**30))
        params=scenario(self.seed_id,self.bias,self.spread)
        self.error=params.pop('bias')
        self.cell.init(**params)
        self.i=0
        self.prev=np.zeros(3)
        self.fatigue=0.
        self.deepest=0.
        self.contact=False
        self.filtered=np.zeros(3)
        self.latched=False
        self.scene=self.cell.target+np.r_[self.error,0.]
        self.final=self.scene.copy()
        self.final[2]+=HEAD+.001
        self.prev_phi=self.potential()
        self.last_t=self.d.time
        return self.obs(),dict(scene_seed=self.seed_id)
    def obs(self):
        c=self.cell
        tcp=self.arm.tcp(self.d)
        h,t,_=c.pose()
        v=self.d.qvel[-6:-3]
        # Approximate local vision. No hidden translation correction.
        x=np.r_[(t-self.scene)/[.002,.002,.01],(c.xyz-tcp)/.001,
                (c.xyz-self.final)/[.002,.002,.01],v/.03,self.prev]
        return np.clip(x,-20,20).astype(np.float32)
    def geometry(self):
        h,t,n=self.cell.pose()
        rel=t-self.cell.target
        return float(np.linalg.norm(rel[:2])),float(-rel[2]),float(n[2])
    def potential(self):
        e,z,_=self.geometry()
        return -2.*(e/.001) - 0.35*abs(LENGTH-z)/.001 + 5.*np.exp(-e/.00055) + 7.*np.clip(z/LENGTH,0.,1.)
    def seated(self):
        c=self.cell
        e,z,up=self.geometry()
        radial=np.linalg.norm((c.pose()[0]-c.target)[:2])
        ids=self.d.contact.geom
        free=not np.isin(ids,c.arm.pad_ids).any()
        return bool(free and self.arm.gap(self.d)>.012 and up>np.cos(np.deg2rad(1.5))
            and max(e,radial)<self.clearance+.000025 and abs(z-LENGTH)<.00012
            and np.linalg.norm(self.d.qvel[-6:-3])<.002 and np.linalg.norm(self.d.qvel[-3:])<.2)
    def release(self):
        c=self.cell
        c.move(c.xyz,.016,6*self.substeps)
        for i in range(10):
            c.move(c.xyz+[0.,0.,.0015],.016,self.substeps)
        stable=True
        for _ in range(10):
            c.move(c.xyz,.016,self.substeps)
            stable &= self.seated()
        return stable and self.arm.tcp(self.d)[2]>PLATE+.014
    def step(self,action):
        a=np.clip(np.asarray(action,dtype=float),-1,1)
        c=self.cell
        cmd=np.clip(c.xyz+SCALE*a,self.final-[.014,.014,0.],self.final+[.014,.014,.023])
        c.move(cmd,steps=self.substeps)
        self.i+=1
        e,z,up=self.geometry()
        tip=c.pose()[1]
        self.deepest=max(z,self.deepest)
        con=self.d.contact
        if len(con): self.fatigue=max(self.fatigue,float(-con.dist.min()))
        out=bool(up<.94 or np.linalg.norm(c.pose()[0]-self.arm.tcp(self.d))>.003)
        bad=bool(not np.isfinite(self.d.qpos).all() or self.d.time<=self.last_t or self.fatigue>.0003)
        self.last_t=self.d.time
        down=bool(cmd[2]<=self.final[2]+1e-8)
        end=down or out or bad
        success=False
        phi=self.potential()
        reward=phi-self.prev_phi-.035-.02*np.linalg.norm(a-self.prev)
        if self.mode=='gated':
            f=lambda x,b: 1/(2*np.cosh(50*x)+b)
            reward=2.5*(f(e,2)+np.exp(-100*e)*f(abs(LENGTH-z),1))-.05*np.linalg.norm(a)-.1*np.linalg.norm(a-self.prev)
            reward+=sum(float(e<.0006 and LENGTH-z<k*LENGTH) for k in [.9,.55,.04])
        if self.mode=='sparse':
            reward=float(z>.001 and not self.latched)
            self.latched |= z>.001
        self.prev_phi=phi
        self.prev=a
        if down and not out and not bad:
            success=bool(self.release())
        if end:
            if self.mode=='dense': reward+=35 if success else -10
            elif self.mode=='sparse': reward+=int(success)
        reason=('invalid' if bad else 'drop' if out else 'seated' if success else
                'release_miss' if down else 'timeout' if self.i>=self.horizon else 'active')
        info=dict(is_success=success,reason=reason,mm_error=e*1e3,mm_depth=z*1e3,
                  mm_best=self.deepest*1e3,mm_penetration=self.fatigue*1e3,scene_seed=self.seed_id)
        return self.obs(),float(reward),end,not end and self.i>=self.horizon,info

def proportional(obs):
    # Fixed geometric control. No true target. Cautious vertical descent.
    err=obs[:2]*2
    cmd=obs[6:8]*2
    return np.r_[np.clip(-cmd*.9-err*.3,-1,1),-.68 if np.linalg.norm(err)<.27 else 0.]
