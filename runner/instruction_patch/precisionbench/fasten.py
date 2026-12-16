"""M3. A free screw, a free L-key, AC-One right-joint targets. No grasp joint, driver motor or scripted release."""
from dataclasses import asdict
from types import SimpleNamespace
from functools import partial
import copy,hashlib,json
import numpy as np
import mujoco as mj
import gymnasium as gym
from gymnasium import spaces
from .core import hash_array,snapshot
from .servo import Servo
from .adapters import System
from .ethernet import free
from .longform import LongProtocol

TASK={k:'mechanical.m3.'+k+'/v1'for k in ('half','drive','undo','store','cycle')}
TEXT={
'half':('将螺钉插至约六毫米，松开并撤离。螺钉应自行支承。','Insert the screw about six millimetres. Release it and withdraw, leaving it supported.'),
'drive':('拿起内六角扳手，旋入螺钉至头部持续承载，拔出扳手。','Pick up the hex key. Turn the screw until its head is seated under sustained load. Withdraw the key.'),
'undo':('用手中的扳手反拧，退至约六毫米深，拔出扳手。','Use the held key to undo the screw to about six millimetres depth and withdraw the key.'),
'store':('放回扳手，取出螺钉并放回供料座，松开并撤离。','Rack the key. Lift the screw out, return it to the feeder, release and retreat.'),
'cycle':('先半插再松爪。用扳手拧到承载，拔出后再反拧至半深。放回扳手和螺钉。','Half-seat and release. Drive to load with the key, withdraw, then undo to half depth. Return both objects.')}
FROZEN=(0,2,3,4)

class M3(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':20}
    def __init__(self,protocol,*,mode,arm='ac',layout='fixture',precision='full',variant='nominal'):
        self.protocol=p=protocol.validate()
        self.mode=mode;self.task=TASK[mode];self.arm=arm;self.layout=layout;self.precision=precision;self.variant=variant
        self.conditional=mode in ('undo','store')or (mode=='drive'and p.start=='handoff')
        if arm!='ac' or variant!='nominal' or p.command=='policy_local':raise ValueError('unsupported M3 configuration')
        if p.reward!='sparse' and p.observation!='state':raise ValueError('privileged reward')
        from robot_views import AC_VIEWS
        if set(p.cameras)-set(AC_VIEWS):raise ValueError('unmounted camera')
        if self.conditional:
            if p.start!='handoff' or layout!='fixture' or precision!='full':raise ValueError('use an archived M3 handoff')
        elif layout not in ('fixture','jitter','variable') or precision not in ('full','coarse','fine'):
            raise ValueError('unknown M3 setup')
        if p.horizon>p.hz*(18 if mode in ('half','store')else 240):raise ValueError('task duration')
        lang=int(p.language=='en')
        self.text=TEXT[mode][lang]
        if not self.conditional:
            # MILLI instruction revision 1. The handoff is already ready for the hex key.
            if p.start=='feed':
                start=('从供料座抓起螺钉。','Pick the screw from the feed pocket. ')[lang]
            else:
                start=('从孔旁的夹持状态开始。','Start with the screw held near the opening. ')[lang]
            if mode=='drive':
                self.text=TEXT['half'][lang]+(' ' if lang else '')+self.text
            self.text=start+self.text
        self.n=6;self.eye=None;self.cache={};self.ended=True;self.last=None;self.case_id=None
        obs=dict(instruction=spaces.Text(max_length=384,charset=set(self.text)),time_s=free(1))
        if p.has_rgb:
            obs.update(exposure_s=free(1),images=spaces.Dict({k:spaces.Box(0,255,(p.width*3//4,p.width,3),dtype=np.uint8)for k in p.cameras}))
        if p.observation!='rgb':
            obs.update(q=free(6),dq=free(6),target_q=free(6),tcp=free(7),target_gripper=free(1),gripper=free(1),finger_q=free(2))
        if p.observation=='state':
            obs.update(screw=free(7),key=free(7),fixture=free(3),feed=free(3),rack=free(3),free_velocity=free(12))
        self.observation_space=spaces.Dict(obs)
        self._compile(0)
    def _compile(self,idx):
        from fastener.sensing import Native,model
        from fastener.pocket import design
        m,d=model(idx);self.case_id=idx
        if not self.conditional:m.opt.timestep=design(0,self.layout,self.precision).step
        self.a=SimpleNamespace(m=m,d=d,a=0,tip='right_tcp',active=slice(0,8))
        self.servo=Servo(self.a,self.protocol);self.action_space=self.servo.action_space
        self.witness=Native(m);self.projection=mj.MjData(m)
    def specification(self):
        kw=dict(arm=self.arm,layout=self.layout,precision=self.precision,variant=self.variant)
        out=dict(task=self.task,protocol=asdict(self.protocol),options=kw)
        if isinstance(self.protocol,LongProtocol):out['timer']='long-1'
        return out
    def sensor_contract(self,wrist='right_wrist'):
        if wrist!='right_wrist':raise ValueError('the M3 actuator chain is on the right')
        from usbbay.bimanual import cams,dual
        from .servo import TCP_AXES
        m=self.a.m;p=self.protocol
        names=tuple(m.joint(j).name for j in range(8))
        reg={}
        for name in p.cameras:
            v=dual.camera(name)
            assert dual.body(v.bodyid.item()).name==cams[name]['parent']
            reg[name]=dict(pos=v.pos.tolist(),quat=v.quat.tolist(),source=cams[name])
        contract=dict(joints=names,order=list(p.cameras),mounts=reg,width=p.width,interval=p.stride,rate=p.hz,kind=p.command,
           base=self.servo.base.tolist(),tip=self.servo.local.tolist(),rot=TCP_AXES.tolist(),limits=m.jnt_range[:8].tolist(),
           axis=m.jnt_axis[:8].tolist(),gain=m.actuator_gainprm[:8,0].tolist(),tool='m3-stock-pads-v1')
        unit={'joint':'rad/m','delta_base':'m/rad/m','delta_tool':'m/rad/m','pose_base':'m/xyzw/m'}
        return System('ac',p.command,p.hz,names,wrist,hashlib.sha256(json.dumps(contract,sort_keys=True).encode()).hexdigest(),
                   'ac-right-M3-v1',unit[p.command],self.task)
    def _advance(self,q,n):
        d=self.a.d;i=self.cursor;j=i+n
        if n<1 or j>len(self.raw):raise RuntimeError('witness capacity')
        d.ctrl[:]=q;z=self.raw[i:j];self.witness.measure(d,z);self.cursor=j
        if not np.isfinite(z).all():raise ArithmeticError('nonfinite physics')
        if z[:,36:48].max()>240.:self.fault='penetration'
        elif z[:,19].max()>0.:self.fault='incident'
        elif z[:,62].max()>3.5:self.fault='speed_stop'
    def reset(self,*,seed=None,options=None):
        from fastener.sensing import load
        from fastener.pocket import design,construct,Motion,program,verify_handoff
        from fastener.baseline import archive
        super().reset(seed=seed)
        if options:raise ValueError('reset overrides disabled')
        if seed is None:seed=int(self.np_random.integers(2**30))
        if seed<0:raise ValueError('seed')
        self.close();self.last=None
        self.cursor=0;self.fault='';self.idx=0
        case=FROZEN[int(seed)%len(FROZEN)]if self.conditional else 0
        if case!=self.case_id:self._compile(case)
        m,d=self.a.m,self.a.d;p=self.protocol
        prefix=None
        if self.conditional:
            x,_,_=archive(case,self.mode)
            mj.mj_resetData(m,d);load(d,x)
            self.start_name=f'checkpoint-{case:03}'
        else:
            c=design(seed,self.layout,self.precision)
            construct(c,(m,d))
            if p.start=='handoff':prefix,_=program(m,c,Motion(stop='arrival'))
            self.start_name='carried'if prefix is not None else 'stock'
        self.witness.reset(d)
        self.block=round(.001/m.opt.timestep)
        k=len(prefix)*self.block if prefix is not None else 0
        self.raw=np.empty((k+self.servo.period*p.horizon,self.witness.width))
        if prefix is not None:
            for u in prefix:
                self._advance(u,self.block)
                if self.fault:break
            self.fault=self.fault or verify_handoff(c,self.raw[:self.cursor])
            if self.fault:self.fault='prefix_'+self.fault
        self.presteps=self.cursor;self.clock0=d.time
        self.start_relative=((d.qpos[8:11]-m.body('fixture').pos)*1.e3).tolist()
        self.ended=False
        return self._observe(),{}
    def _capture(self):
        from fastener.capture import View
        p=self.protocol;m=self.a.m;d=self.projection;s=self.a.d
        if self.eye is None:self.eye=View(m,p.width,p.samples,p.render_threads)
        d.qpos[:]=s.qpos;d.qvel[:]=s.qvel;d.time=s.time;d.ctrl[:]=s.ctrl;mj.mj_forward(m,d)
        return {cam:self.eye.expose(d,cam)[0]for cam in p.cameras}
    def _observe(self):
        p=self.protocol;d=self.a.d;m=self.a.m
        o=dict(instruction=self.text,time_s=np.r_[d.time-self.clock0])
        if p.has_rgb:
            if not self.cache or self.idx%p.stride==0:
                self.cache=self._capture();self.stamp=o['time_s'].copy()
            o.update(images=self.cache,exposure_s=self.stamp)
        if p.observation!='rgb':
            o.update(self.servo.sense(d));o.update(finger_q=d.qpos[6:8])
        if p.observation=='state':
            def body(i):
                a=d.qpos[i:i+7];return np.r_[a[:3]-self.servo.base,np.roll(a[3:],-1)]
            def xyz(k):return m.body(k).pos-self.servo.base
            o.update(screw=body(8),key=body(15),fixture=xyz('fixture'),feed=xyz('feed'),rack=xyz('key_holder'),free_velocity=d.qvel[8:])
        if not self.observation_space.contains(o):raise RuntimeError('M3 sensor contract')
        return snapshot(o)
    def render(self):
        if not self.cache:raise RuntimeError('no RGB')
        return self.cache[self.protocol.cameras[0]].copy()
    def close(self):
        if self.eye is not None:self.eye.close();self.eye=None
        self.cache={};self.ended=True
    def step(self,action):
        if self.ended:raise RuntimeError('reset needed')
        u=np.array(action,dtype=np.float64,copy=True)
        if not self.action_space.contains(u)or not np.isfinite(u).all():raise ValueError('bad M3 command')
        if not self.fault:
            try:seq=self.servo.plan(self.a.d.ctrl,u)
            except ArithmeticError:self.fault='unreachable_pose';seq=[]
            for q,n in seq:
                self._advance(q,n)
                if self.fault:break
        self.idx+=1
        term=bool(self.fault);trunc=bool(not term and self.idx>=self.protocol.horizon)
        self.ended=term or trunc
        o=self._observe();reward=0.
        if self.protocol.reward=='privileged_dense':
            i=self.mode
            target=o['feed']+[0.,0.,.0022]if i=='store' else o['fixture']+[0.,0.,.0022 if i=='drive'else .0082]
            reward=float(.01*np.exp(-np.linalg.norm(o['screw'][:3]-target)/.01))
        if self.ended:
            self.last=self._finish()
            reward+=float(self.last['strict'])-float(term)
        return o,reward,term,trunc,{}
    def _finish(self):
        from fastener.sensing import state
        from fastener.grade import decision
        m=self.a.m;d=self.a.d;dt=m.opt.timestep
        r=self.raw[:self.cursor]
        out=dict(v='M3-1.0',start=self.start_name,conditional=self.conditional,start_part_mm=self.start_relative,
             prefix_steps=self.presteps,prefix_s=self.presteps*dt,elapsed_s=round(d.time-self.clock0,9),
             fault=self.fault,ticks=self.cursor,dt=dt,strict=False,end_state=hash_array(state(d)),integrator_trace=hash_array(r))
        if len(r):
            rate=self.witness.summary()
            v=decision(r,dt,self.mode,rate,m.opt.iterations,self.mode=='drive'and not self.conditional)
            if self.mode=='half':
                tip=self.servo.forward(d.qpos[:6])[0]+self.servo.base
                distance=float(np.linalg.norm(tip-d.qpos[8:11])*1000.)
                v['detail']['tcp_distance_mm']=distance
                v['checks']['withdrawn']=distance>=14.
                v['failed']=[k for k,x in v['checks'].items() if not x]
                v['passed']=not v['failed']
            out.update(detail=v,actuation=rate,strict=bool(not self.fault and v['passed']))
        return out
    def report(self):
        if not self.ended or self.last is None:raise RuntimeError('outcome sealed until episode end')
        return copy.deepcopy(self.last)
def register_fasteners(register):
    for name,task in TASK.items():register(task,partial(M3,mode=name))
