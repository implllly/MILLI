"""Wire routing. The observation contract exposes no cable or latch truth to the visual tracks."""
from .pair import Coordinated
from .ethernet import aspose,free
import numpy as np
ASSEMBLE='panel.branch.retain/v1'
ORDERED='panel.branch.ordered/v1'
TEST='panel.branch.pull/v1'
class Branch(Coordinated):
    task=ASSEMBLE;mode='retain';version='branch-1.0'
    def language(self,k,lang):
        from wirepath.station import ask
        return ask(self.mode,k,lang)
    def design(self,seed):
        from wirepath.station import design
        return design(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from wirepath.meter import Rig,Monitor
        a=Rig(c);return a,Monitor(a)
    def state_space(self):
        return dict(plug=free(7),gate_centres=free(9),fixture=free(7),nodes=free(3*(self.c.n+1)),hinge=free(6),
            angles=free(4*self.c.n),angular_rate=free(3*self.c.n),hinge_rate=free(6),stand=free(3))
    def geometry(self):
        import mujoco as mj
        d=self.clone.d;d.qpos[:]=self.a.d.qpos;mj.mj_forward(self.a.m,d)
        return d
    def state_data(self):
        c=self.c;d=self.geometry();b=self.servos[0].base;t=d.body('plug')
        i=self.a.m.body('span0').id
        nodes=np.vstack([d.xpos[i:i+c.n],d.site('distal').xpos[None,:]])-b
        return dict(plug=aspose(t.xpos-b,t.xmat.reshape(3,3)),fixture=aspose(c.at*.001-b,c.Rm),
            gate_centres=np.concatenate([c.world(p)*.001-b for p in c.gates]),
            nodes=nodes.ravel(),hinge=d.qpos[16:22].copy(),angles=d.qpos[22:].reshape(-1,4)[:,[1,2,3,0]].ravel(),
            angular_rate=self.a.d.qvel[22:].copy(),hinge_rate=self.a.d.qvel[16:22].copy(),stand=c.world(c.terminal)*.001-b)
    def tools(self):
        c=self.c
        return 'AC-One branch clip jig, pinch and cage fingers',dict(offsets_mm=[list(c.left),list(c.right)],
            tilt_deg=[c.ltheta,c.rtheta],signs=[c.lsign,c.rsign],toe_pitch_mm=12.7,pin_radius_mm=.47,
            tool='WP13-01',film='branch-01'),'AC dual A252b WP13'
    def prepare(self,seed):
        from wirepath.station import before
        return before(self.a,seed)
    def start_info(self):
        from wirepath.station import current
        return current(self.a)
    def verify_prefix(self,z):
        from wirepath.station import inspect
        return inspect(self.a,z)
    def cutoff(self,z):
        from wirepath.meter import stop
        return stop(z)
    def view(self,*args):
        from wirepath.capture import Image
        return Image(*args)
    def dense(self,o):
        # Explicit privileged-state mode only. No clip scores or history-based labels as features.
        n=o['nodes'].reshape(-1,3);g=o['gate_centres'].reshape(3,3)
        d=np.linalg.norm(n[:,None,:]-g[None,:,:],axis=-1).min(0)
        return float(.006*np.exp(-d/.014).sum()+.005*np.exp(-np.linalg.norm(o['plug'][:3]-o['stand'])/.02))
    def grade(self,r):
        from wirepath.grade import judge
        return judge(self.a,r,self.witness.summary(),self.mode)
class Ordered(Branch):
    task=ORDERED;mode='ordered'
class Tested(Branch):
    task=TEST;mode='proof'
def register_branches(register):
    for k in (Branch,Ordered,Tested):register(k.task,k)
