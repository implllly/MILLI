"""Two tasks, two hands, three sockets. The natural language request alone changes the selected terminal."""
from .pair import Coordinated
from .ethernet import free,aspose
import gymnasium as gym
import numpy as np
PT='cabinet.terminal.wire/v1'
RETURN='cabinet.terminal.service/v1'
class TerminalStation(Coordinated):
    task=PT;version='pt-1.0';service=False
    def __init__(self,protocol,*,choice='centre',**options):
        from springwire.station import assignment
        self.choice=choice;self.slot=assignment(0,choice)
        super().__init__(protocol,**options)
        self.observation_space.spaces['instruction']=gym.spaces.Text(max_length=320,charset=set(self.text+'0123456789'))
    def specification(self):
        r=super().specification();r['options']['choice']=self.choice
        return r
    def language(self,k,lang):
        from springwire.station import description
        return description(self.design(0),self.slot,k,lang,self.service)
    def reset(self,*,seed=None,options=None):
        from springwire.station import description,assignment,requested
        if seed is None:seed=int(self.np_random.integers(2**30))
        c=self.design(seed);self.slot=assignment(seed,self.choice)
        self.text=description(c,self.slot,self.protocol.start,self.protocol.language,self.service)
        if c==self.c:self.witness=requested(self.a,self.slot)
        return super().reset(seed=seed,options=options)
    def state_space(self):
        return dict(ferrule=free(7),port=free(7),tray=free(7),probe=free(3),wire_end=free(3),terminal_motion=free(6))
    def state_data(self):
        c=self.c;d=self.a.d;q=d.joint('floating').qpos;b=self.servos[0].base
        at=c.world([0,self.slot*c.pitch,0])*.001-b
        v=np.array([d.qpos[i]if i>=0 else 0. for i in self.witness.pos[1:7]])
        return dict(ferrule=np.r_[q[:3]-b,np.roll(q[3:],-1)],port=aspose(at,c.R),tray=aspose(c.world(c.source)*.001-b,c.R),
            probe=d.site('vertex').xpos-b,wire_end=d.site('end').xpos-b,terminal_motion=v)
    def tools(self):
        c=self.c
        return 'AC-One left opposed V-pads and right mounted button driver',dict(slot_mm=list(c.slot),pen_mm=list(c.pen),
              angle_deg=[c.ltheta,c.rtheta],groove=c.slope,open_mm=c.pad_open,film='half-guides-v1'),'AC dual A252b PT01'
    def design(self,seed):
        from springwire.station import design
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from springwire.station import Unit,requested
        x=Unit(c)
        return x,requested(x,self.slot)
    def prepare(self,seed):
        from springwire.station import prelude
        return prelude(self.a,seed)
    def verify_prefix(self,z):
        from springwire.station import initial
        return initial(self.c,self.a.d,z)
    def start_info(self):
        from springwire.station import begin
        return begin(self.c,self.a.d)
    def view(self,*args):
        from springwire.capture import View
        return View(*args)
    def cutoff(self,r):
        from springwire.station import cutoff
        v=cutoff(r)
        if v:return v
        if r[:,20:22].max()>12.:return 'press_limit'
        if r[:,25:28:2].max()>18.:return 'clamp_limit'
        if r[:,24:27:2].max()>19.:return 'pocket_limit'
        return ''
    def dense(self,o):
        return .03*np.exp(-np.linalg.norm(o['ferrule'][:3]-o['port'][:3])/.017)
    def grade(self,r):
        from springwire.station import judge
        return judge(self.witness,r,self.service)
class ServiceStation(TerminalStation):
    task=RETURN;service=True
