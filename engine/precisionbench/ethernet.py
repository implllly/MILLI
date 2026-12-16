"""Industrial 8P8C workcell. Gymnasium backend. No process, network, disk or model access by policies is required.
Only the privileged profile exposes socket geometry. Both starts use the same physical feeder.
"""
from __future__ import annotations
from dataclasses import asdict,replace
from pathlib import Path
from functools import cached_property
import tempfile,math,hashlib
import gymnasium as gym
from gymnasium import spaces
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation as Rot
from ethernet.roll import setup,Cell,Run,ARMS,rot,mm
from ethernet.cert import Scope,branch,audit,selected
from ethernet.trial import observe,move,hand
from ethernet.actor import action,SCALE
from .core import ProtocolSpec,snapshot,hash_array

TASK='industrial.rj45.port5/v1'
TEXT={'zh':'抓住蓝色网线的护套，将水晶头插入交换机最上方的 5 号端口。松开并撤离，不要碰动已有线缆。',
      'en':'Grasp the blue cable by its boot. Insert its plug into port 5 at the top of the switch. Release and withdraw without disturbing the other cables.'}
HELPED={'zh':'将夹持的蓝色水晶头插入交换机最上方的 5 号端口。松开并撤离，保持其余线缆不动。',
        'en':'Insert the held blue connector into port 5 at the top of the switch. Release and withdraw. Leave the other cables in place.'}
from robot_views import AC_VIEWS
CAM={'ac':AC_VIEWS,'l5':('head','wrist_cam'),'piper':('head','robotwin_wrist'),'panda':('head','robotwin_wrist')}
DTYPE=np.float64
def bound(lo,hi):
    return spaces.Box(np.array(lo,DTYPE),np.array(hi,DTYPE),dtype=DTYPE)
def free(n):
    return spaces.Box(-np.inf,np.inf,shape=(n,),dtype=DTYPE)
def aspose(p,r):return np.r_[p,Rot.from_matrix(r).as_quat()]
def nominal(arm,precision,layout,seed):
    if layout.startswith('fx2~'):
        from workpose.registered import configuration
        if arm!='ac':raise ValueError('expected AC-One')
        return configuration(TASK,precision,'nominal',layout)
    options={'short':(100,1,0),'full':(25,14,1),'convergence':(12.5,14,1)}
    step,cord,pad=options[precision]
    c=setup(arm,step_us=step,cord=cord,pad=pad)
    if layout.startswith('wp1~'):
        from workpose.design import parse,network
        if precision=='short':raise ValueError('full cable required')
        return network(c,parse(layout))
    from ac_compare.front import used,setup as front_setup
    if used(arm,layout):return front_setup(c,layout,seed)
    if layout=='screen':return c
    if arm=='ac':c=replace(c,angle=-88.,cx=322.,cy=-119.,reach=336.,beta=11.,flip=False)
    if layout=='fixture':return c
    if layout!='jitter':raise ValueError('layout')
    rng=np.random.default_rng(np.random.SeedSequence([int(seed),4062]))
    return replace(c,cx=c.cx+rng.uniform(-6.,6.),cy=c.cy+rng.uniform(-7.,7.),
        angle=c.angle+rng.uniform(-3.,3.),length=c.length+rng.uniform(-3.,3.),lateral=c.lateral+rng.uniform(-3.,3.))
class CEM:
    """Frozen state actor for the privileged handoff comparison only."""
    def __init__(self):self.W,self.checkpoint=selected()
    def act(self,o):return action(self.W,o['actor_input'])
class RJ45(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':20}
    def __init__(self,protocol:ProtocolSpec,*,arm='l5',precision='full',layout='fixture',optics='reference'):
        self.protocol=p=protocol.validate()
        if p.hz>50:raise ValueError('rj45 control frequency')
        self.arm=arm;self.precision=precision;self.layout=layout
        if arm not in ARMS:raise ValueError('robot')
        self.optics=optics
        from ac_compare.front import used,VIEWS
        views=VIEWS if used(arm,layout)else CAM[arm]
        if layout.startswith('wp1~'):
            from workpose.design import check_protocol,parse
            check_protocol(layout,arm,TASK,p)
            views=parse(layout).cameras
        if optics!='reference':
            from ethernet.panda_sensor import MOUNT,NAME
            if arm!='panda'or optics!=MOUNT:raise ValueError('unavailable optics')
            views=('head',NAME)
        if set(p.cameras)-set(views):raise ValueError('camera is not installed on this embodiment')
        if p.has_rgb and precision=='short':raise ValueError('render the complete dynamic cable for image experiments')
        self.text=(HELPED if p.start=='handoff'else TEXT)[p.language]
        self.c=nominal(arm,precision,layout,0)
        self.a=Cell(self.c,optics=self.optics);self.s=None;self.f=None;self.folder=None
        self.cache={};self.idx=0;self.ended=True;self.last=None
        self.n=self.a.r.n
        upper=float(2*self.a.m.jnt_range[self.n,1]+self.a.r.spec.bias)
        self.maxgap=upper
        if p.command in ('delta_base','delta_tool'):
            lo=np.r_[[-.015]*3,[-.14]*3,0.];hi=np.r_[[.015]*3,[.14]*3,upper]
        elif p.command=='pose_base':
            lo=np.r_[[-1.4]*3,[-1.]*4,0.];hi=np.r_[[1.4]*3,[1.]*4,upper]
        elif p.command=='joint':
            lo=np.r_[self.a.r.low,0.];hi=np.r_[self.a.r.high,upper]
        else:lo=-SCALE;hi=SCALE
        self.action_space=bound(lo,hi)
        obs={'instruction':spaces.Text(max_length=320,charset=set(self.text)), 'time_s':free(1)}
        if p.has_rgb:
            obs['images']=spaces.Dict({name:spaces.Box(0,255,shape=self.resolution(name),dtype=np.uint8)for name in p.cameras})
            obs['exposure_s']=free(1)
        if p.observation!='rgb':
            obs.update(q=free(self.n),dq=free(self.n),tcp=free(7),gripper=free(1),target_q=free(self.n),target_gripper=free(1))
        if p.observation=='rgb_proprio':obs['finger_q']=free(2)
        if p.observation=='state':
            obs.update(plug=free(7),socket=free(7),latch_rad=free(1),leaf_rad=free(8),actor_input=free(19))
        self.observation_space=spaces.Dict(obs)
    def resolution(self,name):
        w=self.protocol.width
        if name=='hand_camera':return (w,w,3)
        return (w*9//16 if name=='wrist_cam'else w*3//4,w,3)
    def specification(self):
        opts=dict(arm=self.arm,precision=self.precision,layout=self.layout)
        if self.optics!='reference':opts['optics']=self.optics
        return dict(task=TASK,protocol=asdict(self.protocol),options=opts)
    def close(self):
        if self.f is not None:self.f.close();self.f=None
        if self.folder is not None:self.folder.cleanup();self.folder=None
        self.cache={};self.ended=True
    def _tool(self,rot):
        return rot@self.a.r.fixed.T@np.diag([1.,-1.,-1.])
    def _world(self,q):
        r=self.a.r
        d=r.d;d.qpos[:self.n]=q;mj.mj_kinematics(self.a.m,d)
        w=d.xmat[r.wrist].reshape((3,3)).copy()
        xyz=d.xpos[r.wrist]+w@r.local
        return xyz,w
    def reset(self,*,seed=None,options=None):
        if self.layout.startswith('fx2~'):
            from workpose.registered import parse
            seed,_=parse(self.layout,seed)
        if self.layout.startswith('wp1~'):
            from workpose.design import check_seed
            seed=check_seed(self.layout,seed)
        super().reset(seed=seed)
        if options:raise ValueError('no per-episode overrides in scored runs')
        if seed is None:seed=int(self.np_random.integers(2**30))
        self.seed_id=int(seed);p=self.protocol
        c=nominal(self.arm,self.precision,self.layout,seed)
        if self.c!=c:
            self.close();self.c=c;self.a=Cell(c,optics=self.optics)
        s=self.s=Run(self.a,False);s.meter=Scope(s.a)
        s.r.orient(c.beta,c.flip)
        s.r.att=c.H@rot(-c.beta)@rot(yaw=180*int(c.flip))@s.r.fixed
        if p.start=='handoff':s.carry(*hand(self.seed_id))
        else:s.reset()
        self.base=s.m.body_pos[1].copy()
        self.clock0=s.d.time;self.ended=False;self.last=None;self.fault='';self.idx=0;self.cache={}
        self.journal=[];self.exposures=0
        return self._observe(),{}
    def _rgb(self,name):
        if name not in self.protocol.cameras:raise ValueError('requested camera outside profile')
        if self.f is None:
            from ethernet.export import Frame
            self.f=Frame(self.a,self.protocol.width,self.protocol.samples,self.protocol.render_threads)
            assert self.f.d is not self.s.d and self.f.d is not self.s.r.d
            self.folder=tempfile.TemporaryDirectory(dir='experiments/rj45')
        from PIL import Image
        path=Path(self.folder.name)/(name+'.png')
        self.f.capture(self.s.d.qpos.copy(),name,path)
        self.exposures+=1
        with Image.open(path)as im:return np.asarray(im.convert('RGB')).copy()
    def render(self):
        if not self.cache:raise RuntimeError('RGB disabled')
        return self.cache[self.protocol.cameras[0]].copy()
    def _observe(self):
        s=self.s;p=self.protocol
        o={'instruction':self.text,'time_s':np.array([s.d.time-self.clock0])}
        if p.has_rgb:
            if not self.cache or self.idx%p.stride==0:
                self.cache={name:self._rgb(name) for name in p.cameras}
                self.stamp=o['time_s'].copy()
            o.update(images=self.cache,exposure_s=self.stamp)
        if p.observation!='rgb':
            xyz,w=self._world(s.d.qpos[:self.n])
            o.update(q=s.d.qpos[:self.n],dq=s.d.qvel[:self.n],tcp=aspose(xyz-self.base,self._tool(w)),
                gripper=np.array([s.r.gap(s.d)*.001]),target_q=s.q,target_gripper=np.array([s.g*.001]))
        if p.observation=='rgb_proprio':o['finger_q']=s.d.qpos[self.n:self.n+2]
        if p.observation=='state':
            j=self.a.j;q=s.d.qpos
            o.update(plug=np.r_[q[j:j+3]-self.base,np.roll(q[j+3:j+7],-1)],
                  socket=aspose(mm(self.c.target())-self.base,self.c.H),latch_rad=q[self.a.il:self.a.il+1],
                  leaf_rad=q[self.a.pin0:self.a.pin0+8],actor_input=observe(s))
        if not self.observation_space.contains(o):raise AssertionError({k:getattr(v,'shape',None) for k,v in o.items()})
        return snapshot(o)
    def _align_log(self,xyz,w,g):
        # Port transforms below are used only for evaluator diagnostics in public command modes.
        s=self.s;c=self.c
        Q=self.c.H.T@w@self.a.r.fixed.T@rot(yaw=180*int(c.flip)).T@rot(-c.beta).T
        s.tip=c.H.T@(xyz*1000.-c.target())-Q@c.offset()
        s.att=Rot.from_matrix(Q).as_rotvec(degrees=True)
        s.g=g
    def _public_command(self,u):
        s=self.s;p=self.protocol
        q0=s.q.copy();gap=s.g
        xyz0,w0=self._world(q0);tool=self._tool(w0)
        n=round(200./p.hz);steps=round(1./p.hz/s.m.opt.timestep)
        if p.command=='pose_base':
            if abs(np.linalg.norm(u[3:7])-1.)>.0001:raise ValueError('quaternion must be unit xyzw')
            delta=u[:3]+self.base-xyz0
            omega=Rot.from_matrix(Rot.from_quat(u[3:7]).as_matrix()@tool.T).as_rotvec()
        elif p.command in ('delta_base','delta_tool'):
            axes=np.eye(3) if p.command=='delta_base'else tool
            delta=axes@u[:3];omega=axes@u[3:6]
        # Plan the subcommands before stepping. Reject unreachable commands without partial execution.
        cmds=[];q=q0
        for j in range(1,n+1):
            t=j/n;g=gap+t*(u[-1]*1000.-gap)
            if p.command=='joint':
                q=q0+t*(u[:-1]-q0)
            else:
                s.r.att=Rot.from_rotvec(omega*t).as_matrix()@w0
                try:q=s.r.solve(xyz0+delta*t,q)
                except ValueError:
                    self.fault='unreachable_pose'
                    return
            cmds.append((q.copy(),g,round(steps*t)-round(steps*(j-1)/n)))
        for q,g,nstep in cmds:
            s.r.command(s.d,q,g);s.q=q
            xyz,w=self._world(q)
            self._align_log(xyz,w,g)
            s.meter.advance(nstep);s.observe('policy')
    def step(self,action):
        if self.ended or self.s is None:raise RuntimeError('reset is required')
        u=np.array(action,DTYPE,copy=True)
        if not self.action_space.contains(u)or not np.isfinite(u).all():raise ValueError('out of bounds')
        p=self.protocol;s=self.s
        if p.command=='policy_local':
            try:move(s,u)
            except ValueError:self.fault='unreachable_pose'
        else:self._public_command(u)
        self.idx+=1;self.journal.append(u)
        if s.d.warning.number.any():self.fault='solver_warning'
        terminated=bool(self.fault)
        truncated=self.idx>=p.horizon and not terminated
        self.ended=bool(terminated or truncated)
        o=self._observe()
        reward=0.
        if p.reward=='privileged_dense':
            v=s.a.pose()
            reward=.03*np.exp(-np.linalg.norm(v[1:3])/3.)+.04*np.clip(v[0]/12.85,0.,1.)
        if self.ended:
            self.last=self._finish()
            reward+=float(self.last['inserted_and_retained'])-float(terminated)
        # No test truth, task events or image segmentation are attached to evaluation observations.
        return o,float(reward),terminated,truncated,{}
    def _finish(self):
        s=self.s
        out=dict(fault=self.fault,inserted_and_retained=False,strict=False,feed_lift=False,elapsed_s=round(s.d.time-self.clock0,8),
                      end_state=hash_array(np.r_[s.d.qpos,s.d.qvel,s.d.ctrl]),v='1.0')
        if not s.meter.parts or self.fault:return out
        z=s.meter.signal()
        end=s.a.pose();after=self.clock0
        # The initial cradle is a permitted contact for a free pickup, not an entry failure.
        idx=np.flatnonzero(z[:,1]>-23.)
        if self.protocol.start=='feed':after=float(z[idx[0],0])if len(idx) else z[-1,0]
        raised=(z[:,3]>z[0,3]+8.)&(z[:,3]>-32.)&(z[:,1]<-25.)&(z[:,15]>.01)&(z[:,16]>.01)&(z[:,20]<.05)
        out['feed_lift']=bool(raised.sum()*s.m.opt.timestep>=.01)
        out['final_pose_mm_deg']=end.round(7).tolist()
        if not out['feed_lift'] or end[0]<11.69:return out
        test=branch(s)
        r=audit(s,z,test,after)
        out['detail']=r
        out['inserted_and_retained']=bool(all(val for name,val in r['checks'].items()if name!='control'))
        out['strict']=r['passed']
        return out
    def report(self):
        if not self.ended or self.last is None:raise RuntimeError('score is sealed until the episode ends')
        return snapshot_nested(self.last)
def snapshot_nested(x):
    import copy
    return copy.deepcopy(x)
