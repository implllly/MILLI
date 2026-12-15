"""Relay base installation on NS 35/7.5. User actions drive both arms throughout the scored episode."""
import numpy as np
from .pair import Coordinated
from .ethernet import free,aspose
DIN='cabinet.relay.ns35/v1'
class RailStation(Coordinated):
    task=DIN;version='rail-1.0'
    def language(self,k,lang):
        from railmount.station import TEXT
        return TEXT[k][lang]
    def state_space(self):
        return dict(module=free(7),bay=free(7),pawl=free(2))
    def state_data(self):
        c=self.c;d=self.a.d;q=d.joint('free_base').qpos;j=d.joint('flexure')
        base=self.servos[0].base
        return dict(module=np.r_[q[:3]-base,np.roll(q[3:],-1)],bay=aspose(c.world([0,c.bay,0])*.001-base,c.R),
            pawl=np.r_[j.qpos,j.qvel])
    def tools(self):
        c=self.c
        return 'AC-One paired elastomer strips on '+c.hand+' gripper',dict(hand=c.hand,pad_mm=c.pad,offset_mm=[-10.3,10.3],reverse=c.reverse),'AC dual A252b NS35'
    def design(self,seed):
        from railmount.station import design
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from railmount.station import Panel,Watch
        x=Panel(c)
        if x.d.ncon:raise ValueError('initial contact or overlap')
        return x,Watch(x.m,c,True)
    def prepare(self,seed):
        from railmount.station import prelude
        return prelude(self.a,seed)
    def verify_prefix(self,z):
        from railmount.station import initial
        return initial(self.c,self.a.d,z)
    def start_info(self):
        from railmount.station import begin
        return begin(self.c,self.a.d)
    def view(self,*args):
        from railmount.capture import View
        return View(*args,opts=dict(film='half-guides-v1'))
    def cutoff(self,z):
        from railmount.station import cutoff
        return cutoff(z)
    def dense(self,o):
        return .03*np.exp(-np.linalg.norm(o['module'][:3]-o['bay'][:3])/.017)
    def grade(self,z):
        from railmount.station import judge
        return judge(self.witness,z)

DIN2='cabinet.relay.ns35/v2'
class ProfiledRailStation(RailStation):
    """Same controls with separate collision volumes for the moulded base and release teeth."""
    task=DIN2;version='rail-2.0'
    def assemble(self,c):
        from railmount.profiled import ProfiledPanel
        from railmount.station import Watch
        x=ProfiledPanel(c)
        if x.d.ncon:raise ValueError('initial contact or overlap')
        return x,Watch(x.m,c,True)
    def tools(self):
        k,p,v=super().tools()
        return k,dict(p,neighbours='mould-2',film='half-guides-v1'),v
