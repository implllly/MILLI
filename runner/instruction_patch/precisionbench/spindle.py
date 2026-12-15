"""AC-One spindle workcells. Command, observation and natural-language interfaces are independent."""
from .pair import Coordinated
from .ethernet import free,aspose
import numpy as np
SEAT='machine.spindle.seat/v1'
CLIP='machine.spindle.retain/v1'
PROOF='machine.spindle.prove/v1'
class Seating(Coordinated):
    task=SEAT;version='sp-1.0';mode='bearing'
    def language(self,k,lang):
        from spindlering.station import instruction
        return instruction(self.mode,k,lang)
    def state_space(self):
        return dict(bearing=free(7),inner_angle=free(1),axis=free(7),clip=free(7),holes=free(6),pins=free(6))
    def state_data(self):
        c=self.c;d=self.a.d;b=self.servos[0].base
        def q(k):
            r=d.joint(k).qpos
            return np.r_[r[:3]-b,np.roll(r[3:],-1)]
        def both(k):return np.r_[d.site(k+'p').xpos-b,d.site(k+'m').xpos-b]
        return dict(bearing=q('outer_race'),inner_angle=d.joint('inner_race').qpos,axis=aspose(c.at*.001-b,c.R),
                    clip=q('ring'),holes=both('eye'),pins=both('tip'))
    def tools(self):
        c=self.c
        return 'AC-One, left V pads and right expanding pliers',dict(frame_mm=[list(c.slot),list(c.bracket)],angle_deg=[c.ltheta,c.rtheta],
                  nominal_gap_mm=c.gap*2,ratio=c.ratio,enclosure=c.enclosure,film='half-guides-v1'),'AC dual A252b SP01'
    def design(self,seed):
        from spindlering.station import design
        return design(seed,self.layout,self.precision,'short_race'if self.variant=='short_datum'else self.variant)
    def assemble(self,c):
        from spindlering.station import Module,Watch
        if self.variant=='short_datum':
            from spindlering.datum import Datum
            x=Datum(c)
        else:x=Module(c)
        return x,Watch(x)
    def prepare(self,seed):
        from spindlering.station import prelude
        return prelude(self.a,self.mode,seed)
    def verify_prefix(self,z):
        from spindlering.station import initial
        return initial(self.a,z,self.mode)
    def start_info(self):
        from spindlering.station import begin
        return begin(self.a,self.mode)
    def view(self,*args):
        from spindlering.capture import View
        return View(*args)
    def cutoff(self,r):
        from spindlering.station import cutoff
        return cutoff(r)
    def dense(self,o):
        u=np.linalg.norm(o['bearing'][:3]-o['axis'][:3]);v=np.linalg.norm(o['clip'][:3]-o['axis'][:3])
        return .022*np.exp(-u/.018)+(.013*np.exp(-v/.013)if self.mode!='bearing'else 0.)
    def grade(self,r):
        from spindlering.station import judge
        return judge(self.witness,r,self.mode)
class Retain(Seating):
    task=CLIP;mode='install'
class Proof(Seating):
    task=PROOF;mode='complete'
