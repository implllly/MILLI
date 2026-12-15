"""Hardware-limited AC-One O-ring placement and installation. World-state and image tracks are separate."""
from .pair import Coordinated
from .ethernet import free,aspose
import numpy as np
TRANSFER='hydraulics.seal.transfer/v1'
INSTALL='hydraulics.seal.install/v1'
class Journal:
    """Only arm configuration boundaries are needed in addition to the high-rate witness."""
    def __init__(self,x):
        self.a=x;self.width=x.meter.width
    def advance(self,d,z):
        if d.time==0.:
            self.arm=[];self.at=[];self.n=0
        self.a.meter.advance(d,z)
        self.n+=len(z)
        self.at.append(self.n)
        self.arm.append(d.qpos[:16].copy())
class Transfer(Coordinated):
    task=TRANSFER;mode='transfer';version='seal-1.0'
    def language(self,k,lang):
        from pistongland.station import request
        return request(self.mode,k,lang)
    def state_space(self):
        return dict(centres=free(3*self.c.n),material_xyzw=free(4*self.c.n),slides=free(8),axis=free(7),
                    pickup=free(3),seal=free(3))
    def state_data(self):
        c=self.c;d=self.a.d;b=self.servos[0].base
        p=d.qpos[24:].reshape(c.n,7)
        centres=p[:,:3]-b
        return dict(centres=centres.ravel(),material_xyzw=p[:,[4,5,6,3]].ravel(),slides=d.qpos[16:24],
                    axis=aspose(c.at*.001-b,c.Rm),pickup=c.world(c.pickup)*.001-b,seal=centres.mean(0))
    def design(self,seed):
        from pistongland.station import design
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from pistongland.production import Production
        a=Production(c)
        return a,Journal(a)
    def tools(self):
        c=self.c
        return 'AC-One, left arcuate pads and right spring sleeve',dict(frame_mm=[list(c.socket),list(c.clevis)],
             angle_deg=[c.ltheta,c.rtheta],pad_radius=c.bay,pad_arc=c.reach_deg,petals=8,removed=c.missing,
             face_angle=c.offset,film='half-guides-v1'),'AC dual A252b OR01'
    def prepare(self,seed):
        from pistongland.station import prelude
        return prelude(self.a,self.mode,seed)
    def start_info(self):
        from pistongland.station import current
        return current(self.a,self.mode)
    def verify_prefix(self,z):
        from pistongland.station import inspect
        return inspect(self.a,z,self.mode)
    def cutoff(self,z):
        from pistongland.cycle import stop
        return stop(z)
    def view(self,*args):
        from pistongland.capture import Image
        return Image(*args)
    def dense(self,o):
        c=self.c;g=o['axis'][:3].copy()
        if self.mode=='transfer':g[2]+=c.start*.001
        return .02*np.exp(-np.linalg.norm(o['seal']-g)/.018)
    def grade(self,r):
        from pistongland.grade import judge
        return judge(self.a,r,self.witness.arm,self.mode,sample_ticks=self.witness.at)
class Install(Transfer):
    task=INSTALL;mode='install'
