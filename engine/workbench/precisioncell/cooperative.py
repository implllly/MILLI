"""AC-One bimanual track. Independent left/right servo chains, original three cameras."""
import gymnasium as gym
from .scene import *
from .programs import Goal,Task,SPLITS,streams
from .control import ik,DELTA,PERIOD,SAMPLE
def order(n,scene,goal,z,e,held=False):
    return Task(n,scene,(Goal('duo' if scene=='carrier'else 'guard','carrier' if scene=='carrier'else 'green',goal),),tuple(z.split('|')),tuple(e.split('|')),goal,held)
DUAL={t.name:t for t in [
    order('carry_crossbar','carrier','move','双臂同时夹住把手，抬过隔板，放在白色定位框中。|双手将横架越过中间的凸台，落在白线内。','Use both grippers to move the carrier over the fence onto the white marks.|Lift the crossbar by both handles, cross the ridge and seat it in the white outlines.'),
    order('index_crossbar','carrier','index','双手将横架抬过隔板，转到斜框的方向再放下。|用双臂搬运横架，使两端与倾斜的白框对齐。','Lift the carrier with both hands and align it to the slanted marks beyond the fence.|Rotate the crossbar in transit and seat both ends on the white outlines.'),
    order('raise_crossbar','carrier','raise','双手将横架抬过中间的挡板，架在两座高台上。|用两侧把手抬起横架，让高台同时支撑两端。','Use both handles to set the carrier on the two raised rests across the divider.|Lift over the rib and bridge both elevated supports.'),
    order('dock_crossbar','carrier','dock','双臂抬起横架，越过隔板后转向，把两端落在斜置的高台上。|水平搬起横架，在空中转向，让两座斜置高台同时受力。','Lift with both arms, turn after clearing the fence and land on both offset risers.|Carry the bar level, adjust yaw and seat both ends on the raised diagonal fixture.',True),
    order('press_together','interlock','pair','双手同时按住红绿按钮半秒，再一起松开。|同步压下两个按键至少半秒，随后都放开。','Hold red and green together for half a second, then release both.|Press both switches simultaneously, hold for half a second and let go.'),
    order('hold_and_slide','interlock','activate','左手按住绿色键，右手把滑块送到绿端，再放开绿键。|持续按绿键，同时用右爪移动滑块至绿色标记，最后松手。','Hold green with the left hand while the right moves the slider to green, then release.|Keep the green button down until the right gripper shifts the lock to green.'),
    order('reverse_interlock','interlock','release','左手保持绿键按下，右手将滑块退到红端，最后松开按钮。|按住绿色键，将右侧的滑块送回红端后再松手。','Keep the left switch down while the right returns the slider to red. Release last.|Hold green throughout the return stroke to red, then release.',True)
]}
def available(split):
    if split not in SPLITS:raise ValueError(split)
    if split=='objects':return ()
    return tuple(n for n,t in DUAL.items() if split in ('debug','challenge_debug')or t.held==(split=='composition'))
class CoopScene(Scene):
    robot_xml=(DATA/'dual.xml').read_text()
    cameras=json.loads((DATA/'dual.json').read_text())
    actuators=16
    def board(self):
        self.center[0]-=10
        self.center[1]=self.r.uniform(-5.,5.)
        self.phi*=.37
        self.b.set('pos',' '.join(map(str,self.center*.001)))
        self.b.set('euler',f'0 0 {self.phi}')
        super().board()
    def make_carrier(self):
        b=self.b
        self.mode=self.ic
        sign=self.r.choice([-1,1])
        x=sign*36.
        self.height=16. if self.ic in ('raise','dock') else 2.
        a=self.r.choice([-1,1])*radians(9.5) if self.ic in ('index','dock') else 0.
        src=v(x,0,5.15)
        at=self.at(*src)
        self.items['carrier']=Item('carrier','rigid',14.,10.,at,self.phi,19.)
        bar=body(self.w,'carrier',at,self.phi)
        add(bar,'freejoint',name='load')
        box(bar,(0,0,0),(24,163,10),'steel',m=112*self.mass,n='bridge')
        for j,tag in [(1,'L'),(-1,'R')]:
            box(bar,(0,69*j,14),(18,14,18),'teal',m=16*self.mass,n='handle_'+tag,mu=self.mu)
            box(bar,(0,69*j,23.1),(13,1,.2),'ivory',vis=True)
            bolt(bar,(0,53*j,5.08),2.2)
            p=v(-x,0,0)+R(a)@v(0,j*68,0)
            box(b,p+z(self.height/2.),(29,25,self.height),'navy',a,n='dock_'+tag)
            frame(b,p+z(self.height+.08),24,20,1.35,.16,'ivory',a)
        box(b,z(10),(8,178,20),'wire',n='divider')
        for j in range(-6,7):box(b,(0,j*13,20.1),(6.,5.,.2),'amber',vis=True)
        self.site('across',v(-x,0,self.height),a,tol=(5.,3.,1.6)[self.level],angular=(4.,2.5,1.5)[self.level])
    def make_interlock(self):
        b=self.b
        self.mode=self.ic
        for j,n,col in [(1,'green','green'),(-1,'red','red')]:
            if n=='red'and self.ic!='pair':break
            p=v(self.r.uniform(-26.,26.),j*self.r.uniform(65.,75.),0)
            cyl(b,p+z(4),21,8,'ink')
            ring(b,p+z(8.16),19,17,.32,'steel')
            origin=self.at(*(p+z(17.5)))
            key=body(self.w,n,origin,self.phi)
            add(key,'joint',name=n+'_travel',type='slide',axis='0 0 -1',range=(0,.006),stiffness=245,damping=2.,solreflimit='.004 1')
            cyl(key,(0,0,0),14,6,col,m=11*self.mass,n=n+'_key')
            cyl(key,(0,0,-3.65),8,1.3,'ink',m=1)
            ring(key,z(3.12),7,5.6,.2,'ivory')
            self.items[n]=Item(n,'press',28,6,origin,self.phi,0.)
        if self.ic=='pair':return
        p=v(0,-70,0)
        box(b,p+z(3),(100,46,6),'ink')
        box(b,p+z(6.1),(79,5,.2),'wire',vis=True)
        for j in (-1,1):
            box(b,p+v(43*j,0,6.12),(3,25,.24),'green'if j>0 else 'red',vis=True)
            box(b,p+v(0,17*j,7),(92,4,2),'steel')
        at=self.at(*(p+z(18)))
        w=body(self.w,'lock',at,self.phi)
        add(w,'joint',name='rail',type='slide',axis='1 0 0',range=(-.029,.029),damping=2.,frictionloss=.19)
        box(w,(0,0,0),(19,16,22),'blue',m=22*self.mass,n='handle_R')
        box(w,(0,0,11.1),(15,1,.2),'ivory',vis=True)
        self.init['rail']=-.029 if self.ic=='activate'else .029
        self.items['lock']=Item('lock','slider',16,22,at,self.phi,2.,q0=self.init['rail'])
        self.travel['lock']=-self.init['rail']

LL=v(.19,-.041,.006,-1.14,.0009);LH=v(.438,.194,.137,1.18,.072)
RL=v(.19,-.194,.006,-1.14,.0009);RH=v(.438,.041,.137,1.18,.072)
def double_ik(t):
    l=t[:5].copy();l[1]-=.5
    return np.concatenate([ik(*l),ik(*t[5:])])
class PairServo:
    def __init__(self,m,d):
        self.m=m;self.d=d
        self.target=v(.356,.077,.104,0.,.035,.356,-.077,.104,0.,.035)
        self.lo,self.hi=m.actuator_ctrlrange.T
        self.sites=[m.site(n+'_tcp').id for n in ('left','right')]
        self.blocked=0
        self.nstep=round(SAMPLE/m.opt.timestep)
        q=double_ik(self.target)
        assert np.all(q>=self.lo)&np.all(q<=self.hi)
        d.qpos[:16]=q;d.ctrl[:]=q
        mj.mj_forward(m,d);mj.mj_step(m,d,nstep=round(.16/m.opt.timestep));mj.mj_forward(m,d)
        assert np.max(abs(self.read()-self.target))<1e-6
    def read(self):
        d=self.d;out=[]
        for i,k in enumerate(self.sites):
            r=d.site_xmat[k].reshape(3,3)
            out.extend([*d.site_xpos[k],math.atan2(-r[0,1],r[1,1]),sum(d.qpos[8*i+6:8*i+8])])
        return np.array(out)
    def act(self,action,judge):
        a=np.array(action,dtype=float)
        if a.shape!=(10,)or not np.isfinite(a).all() or np.max(np.abs(a))>1.000001:raise ValueError("10 normalized control increments required")
        aim=np.clip(self.target+a*np.tile(DELTA,2),np.r_[LL,RL],np.r_[LH,RH])
        n=round(PERIOD/SAMPLE)
        step=(aim-self.target)/n
        for j in range(n):
            u=self.target+step
            try:
                q=double_ik(u)
                if np.any(q<self.lo) or np.any(q>self.hi):raise ValueError
            except ValueError:
                self.blocked+=1;step*=0
            else:
                self.target=u;self.d.ctrl[:]=q
            mj.mj_step(self.m,self.d,nstep=self.nstep)
            judge.observe(self.d)
        mj.mj_fwdPosition(self.m,self.d)

class JointJudge:
    """Require simultaneous force-bearing arm contacts and passive post-release stability."""
    def __init__(self,s,m,d,servo):
        self.s=s;self.m=m;self.servo=servo
        self.steps=0;self.reason='';self.done=False
        self.held=self.peak=self.end=0;self.lifted=False;self.used=False
        self.peak_force=self.depth=0.;self.tilt=0.;self.first=[None,None]
        self.events=[];self.pair=s.mode=='pair'
        self.carrier=s.task.scene=='carrier'
        self.pads={m.geom(side+'_pad'+str(k+1)).id:1<<(2*j+k) for j,side in enumerate(('left','right'))for k in (0,1)}
        self.names=[m.geom(i).name for i in range(m.ngeom)]
        self.bodies=[m.body(int(z)).name for z in m.geom_bodyid]
        self.fingers={'left_link7','left_link8','right_link17','right_link18'}
    def mark(self,msg):
        self.events.append(dict(event=msg,at_s=round(self.steps*SAMPLE,4)))
    def observe(self,d):
        if self.reason or self.done:return
        self.steps+=1
        c=d.contact
        if not np.isfinite(d.qpos).all() or d.warning.number.any():self.reason='solver';return
        mask=0;holds=0;total=0.;hands=False
        if d.ncon:
            self.depth=max(self.depth,-float(c.dist.min())*1000)
            if self.depth>.70:self.reason='penetration';return
            for (a,b),k in zip(c.geom,c.efc_address):
                if k<0:continue
                f=d.efc_force[k]
                if f<.002:continue
                if self.bodies[b]in self.fingers:a,b=b,a
                if self.bodies[a]in self.fingers:
                    hands=True;total+=f
                    if self.bodies[b]in self.fingers:self.reason='hand_collision';return
                    if a in self.pads:
                        bit=self.pads[a]
                        if self.names[b]in (('handle_L','green_key') if bit<4 else ('handle_R','red_key')):mask|=bit
                if self.names[b]=='bridge':a,b=b,a
                if self.names[a]=='bridge':
                    if self.names[b]=='dock_L':holds|=1
                    if self.names[b]=='dock_R':holds|=2
                    if self.names[b]=='divider':self.reason='struck_divider';return
            self.peak_force=max(self.peak_force,total)
            if total>65.:self.reason='overload';return
        height=d.site_xpos[self.servo.sites,2].min()*1000
        final=False
        if self.carrier:
            pos,theta=self.s.location(d,'carrier')
            tilt=math.degrees(math.acos(np.clip(d.body('carrier').xmat[8],-1.,1.)))
            self.tilt=max(self.tilt,tilt)
            if tilt>5.5:self.reason='tilt';return
            if pos[2]<6:self.reason='drop';return
            self.held=self.held+1 if mask==15 and pos[2]>39. else 0
            if pos[2]>38 and mask!=15:self.reason='lost_grip';return
            if self.held*SAMPLE>=.12 and not self.lifted:self.lifted=True;self.mark('simultaneous_lift')
            target=self.s.sites['across']
            seated=holds==3 and abs(pos[2]-target.at[2]-5.)<.5 and np.linalg.norm(pos[:2]-target.at[:2])<target.tol
            if self.lifted and seated and not self.used:self.used=True;self.mark('both_supports')
            final=self.used and seated and abs(angle(theta-target.a))<=radians(target.angular) and height>pos[2]+34 and tilt<1.5 and np.max(abs(d.qvel[16:19]))<.004
        else:
            left=float(d.joint('green_travel').qpos[0])
            l_ok=bool(left>.0043 and mask&3)
            if self.pair:
                right=float(d.joint('red_travel').qpos[0])
                r_ok=bool(right>.0043 and mask&12)
                for j,down in enumerate((l_ok,r_ok)):
                    if down and self.first[j] is None:self.first[j]=self.steps
                if None not in self.first and abs(self.first[0]-self.first[1])*SAMPLE>(.14,.08,.04)[self.s.level]:self.reason='desync';return
                self.held=self.held+1 if l_ok and r_ok else 0
                if self.held*SAMPLE>=.5 and not self.used:self.used=True;self.mark('both_held')
                final=self.used and max(left,right)<.0012 and height>44.
            else:
                error=abs(d.joint('rail').qpos[0]-self.s.travel['lock'])
                self.held=self.held+1 if l_ok and (mask&12)==12 else 0
                if error<.054 and not self.used and not l_ok:self.reason='interlock_open';return
                if self.held*SAMPLE>.120 and error<.0015 and not self.used:
                    self.used=True;self.mark('guarded_motion')
                final=self.used and error<.002 and left<.0012 and height>49.
        self.peak=max(self.peak,self.held)
        self.end=self.end+1 if final and not hands else 0
        if self.end*SAMPLE>=.22:self.mark('released');self.done=True
    def report(self):
        return dict(success=int(self.done),reason='success' if self.done else self.reason or
            ('not_released' if self.used else 'incomplete' if self.peak else 'no_overlap'),
            events=self.events,both_ms=self.peak*5,tilt_deg=round(self.tilt,4),max_penetration_mm=round(self.depth,5),
            max_finger_load_n=round(self.peak_force,4),blocked=self.servo.blocked,
            completed=len(self.events),required=3 if self.carrier else 2)
class DualCell(gym.Env):
    metadata={'render_modes':['rgb_array'],'render_fps':25}
    def __init__(self,task='carry_crossbar',split='train',index=0,level=1,lang='zh',
                 cameras=('head','left_wrist','right_wrist'),width=320,dt=.0005,render_mode='rgb_array',optics='realtime',spp=8,threads=1):
        if task not in available(split):raise ValueError((task,split))
        if set(cameras)-set(CoopScene.cameras)or len(set(cameras))!=len(cameras):raise ValueError(cameras)
        if width not in (128,160,224,256,320,448,640):raise ValueError(width)
        if dt not in (.001,.0005,.00025)or optics not in ('cycles','realtime','site')or lang not in ('zh','en'):raise ValueError
        self.task=DUAL[task];self.split=split;self.index=index;self.level=level;self.lang=lang;self.dt=dt
        self.render_mode=render_mode;self.width=width;self.cameras=tuple(cameras);self._renderer=None;self._ended=True
        self.optics=optics;self.spp=spp;self.threads=threads
        charset=tuple(sorted(set(''.join(t for b in DUAL.values()for t in b.en+b.zh))))
        d={n:gym.spaces.Box(0,255,(width*3//4,width,3),np.uint8)for n in self.cameras}
        d.update(robot=gym.spaces.Box(-np.inf,np.inf,(52,),np.float32),
                 instruction=gym.spaces.Text(max_length=320,charset=charset))
        self.observation_space=gym.spaces.Dict(d)
        self.action_space=gym.spaces.Box(-1.,1.,(10,),np.float32)
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        self.close()
        opts={}if options is None else dict(options)
        if set(opts)-{'index'}:raise ValueError(opts)
        i=opts.get('index',self.index if seed is None else int(seed))
        self.scene=s=CoopScene(self.task,self.split,i,self.level)
        self.m=m=s.model(False,self.dt);self.d=d=s.init_data(m)
        self.servo=PairServo(m,d)
        self.judge=JointJudge(s,m,d,self.servo)
        self.instruction=self.task.instruction(self.lang,self.split in ('language','combined'))
        self.t=0;self._ended=False
        return self.observe(),{}
    def observe(self):
        d=self.d
        r=np.concatenate((d.qpos[:16],d.qvel[:16],self.servo.read(),self.servo.target)).astype(np.float32)
        return dict(instruction=self.instruction,robot=r,**{n:self.render(n)for n in self.cameras})
    def render(self,camera='head'):
        if camera not in self.scene.cameras:raise ValueError(camera)
        if self._renderer is None:
            if self.optics=='realtime':
                from .vision import Eyes
                self._renderer=Eyes(self.scene,self.width)
            else:
                from .rays import RayEyes
                self._renderer=RayEyes(self.scene,self.width,self.spp,self.threads,site=self.optics=='site')
        return self._renderer.capture(self.d,camera)
    def step(self,action):
        if self._ended:raise gym.error.ResetNeeded("reset before step")
        self.servo.act(action,self.judge);self.t+=1
        end=bool(self.judge.done or self.judge.reason)
        trunc=not end and self.t>=365
        self._ended=end or trunc
        return self.observe(),float(self.judge.done),end,trunc,self.judge.report()if self._ended else {}
    def close(self):
        if self._renderer is not None:self._renderer.close();self._renderer=None
        self._ended=True
