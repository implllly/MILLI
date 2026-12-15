"""Keyed board insertion and passive rear lock."""
import numpy as np
from .pair import Coordinated
from .ethernet import free,aspose
M2='electronics.storage.m2_2280/v1'
class ModuleStation(Coordinated):
    task=M2;version='edge-1.0'
    def language(self,k,lang):
        from edgekey.station import TEXT
        return TEXT[k][lang]
    def state_space(self):
        return dict(card=free(7),socket=free(7),latch=free(2),spring_deflection=free(67))
    def state_data(self):
        from edgekey.form import PINS
        d=self.a.d;c=self.c
        q=d.joint('free_card').qpos;base=self.servos[0].base
        springs=[0. if n==c.missing else d.joint('leaf%02d'%n).qpos[0] for n,y,s in PINS]
        return dict(card=np.r_[q[:3]-base,np.roll(q[3:],-1)],socket=aspose(c.world([0.,0.,2.94])*.001-base,c.R),
            latch=np.r_[d.joint('turn').qpos,d.joint('leaf_cam').qpos],spring_deflection=np.asarray(springs))
    def tools(self):
        from edgekey.station import TOOLS,CAM_TAG
        names='dx dy hl neutral reverse hr back offset_y tool'.split()
        return TOOLS,{k:getattr(self.c,k)for k in names},CAM_TAG
    def design(self,seed):
        from edgekey.station import design
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from edgekey.station import Pair,Watch
        x=Pair(c)
        if x.d.ncon:raise ValueError('initial contact or overlap')
        return x,Watch(x.m,c,True)
    def prepare(self,seed):
        from edgekey.station import prelude
        return prelude(self.a,seed)
    def verify_prefix(self,raw):
        from edgekey.station import prefix_result
        return prefix_result(self.c,self.a.d,raw)
    def start_info(self):
        from edgekey.station import front
        return front(self.c,self.a.d).tolist()
    def view(self,*args):
        from edgekey.capture import View
        return View(*args)
    def cutoff(self,z):
        from edgekey.station import cutoff
        return cutoff(z)
    def dense(self,o):
        return .05*np.exp(-np.linalg.norm(o['socket'][:3]-o['card'][:3])/.008)
    def grade(self,z):
        from edgekey.station import v1_score
        return v1_score(self.witness,z)
