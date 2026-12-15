"""Bench-mounted lens seating and threaded retention through the generic AC-One interface."""
from .pair import Coordinated
from .ethernet import aspose,free
import numpy as np
GLASS='optics.lens.seat/v1'
COLLAR='optics.lens.retain/v1'
class Lens(Coordinated):
    task=GLASS;mode='seat';version='optical-1.0'
    def language(self,k,lang):
        from opticalseat.station import ask
        return ask(self.mode,k,lang)
    def design(self,seed):
        from opticalseat.station import design
        if self.protocol.start=='handoff'and self.variant not in ('nominal','soft','hard','thin','thick'):
            raise ValueError('invalid variant for physical handoff')
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from opticalseat.spring import Sprung,PadMeter
        a=Sprung(c);return a,PadMeter(a)
    def state_space(self):
        return dict(lens=free(7),retainer=free(7),barrel=free(7),lens_supply=free(3),ring_supply=free(3),
            springs=free(6),lens_velocity=free(6),retainer_velocity=free(6))
    def state_data(self):
        d=self.a.d;c=self.c;b=self.servos[0].base
        # Robot-base frame, metres, quaternions in xyzw order. Free-joint angular velocities are local to each object.
        def pose(j):
            q=d.qpos[j:j+7]
            return np.r_[q[:3]-b,q[[4,5,6,3]]]
        return dict(lens=pose(16),retainer=pose(23),barrel=aspose(.001*c.at-b,c.Rm),
            lens_supply=.001*c.world(c.stage)-b,ring_supply=.001*c.world(c.parked)-b,springs=d.qpos[30:36].copy(),
            lens_velocity=d.qvel[16:22].copy(),retainer_velocity=d.qvel[22:28].copy())
    def tools(self):
        c=self.c
        return 'AC-One, edge fingers and internal friction spanner',dict(offsets_mm=[list(c.left),list(c.right)],
            tilt_deg=[c.ltheta,c.rtheta],tip_radius_mm=[c.radiusL,c.radiusR],finger_pitch_mm=[c.pitchL,c.pitchR],
            signs=[c.lsign,c.rsign],film='optics-01'),'AC dual A252b OP01'
    def prepare(self,seed):
        from opticalseat.station import before
        return before(self.a,self.mode,seed)
    def start_info(self):
        from opticalseat.station import current
        return current(self.a,self.mode)
    def verify_prefix(self,z):
        from opticalseat.station import inspect
        return inspect(self.a,z,self.mode)
    def cutoff(self,z):
        from opticalseat.runflex import stop_flex
        return stop_flex(z)
    def view(self,*args):
        from opticalseat.capture import Image
        return Image(*args)
    def dense(self,o):
        # Only available under the explicit privileged-state track.
        centre=o['barrel'][:3]
        a=np.linalg.norm(o['lens'][:3]-centre)
        b=np.linalg.norm(o['retainer'][:3]-centre)
        return float(.01*np.exp(-a/.012)+(.01*np.exp(-b/.018)if self.mode=='assemble'else 0.))
    def grade(self,r):
        from opticalseat.grade import judge
        return judge(self.a,r,self.witness.summary(),self.mode)
class Retain(Lens):
    task=COLLAR;mode='assemble'
def add_optics(register):
    register(GLASS,Lens)
    register(COLLAR,Retain)
