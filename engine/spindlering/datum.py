"""Width-aware initialization, with the feed land fixed in world coordinates.
No action or pose is modified after simulation starts. Keep 'short_race' as a diagnostic
drop test and 'short_datum' as the manufacturing-variation test.
"""
from .station import Module,mj
import numpy as np
class Datum(Module):
    def reset(self):
        super().reset()
        d,m,c=self.d,self.m,self.c
        assert d.time==0. and not d.qvel.any() and c.width_b==11.952
        z=d.joint('outer_race').qpos
        z[2]+=.0005*(c.width_b-12.)
        mj.mj_forward(m,d)
        cap=[1.e3*(d.geom('pylon'+str(i)).xpos[2]+m.geom('pylon'+str(i)).size[0]+m.geom('pylon'+str(i)).size[1]) for i in range(3)]
        assert d.ncon==0 and np.max(np.abs(z[2]*1.e3-c.width_b*.5-np.array(cap)-c.drop))<1.e-8
