"""DP15. Neither a policy nor a pre-solved motion is bundled with a task."""
from .pair import Coordinated
from .ethernet import aspose,free
import numpy as np

ORDERS={
'lift':('Lift the bridge plate at the waist and hold it steadily away from the stock supports.',
        '夹持桥板腰部，提离料座并稳定保持。'),
'first':('Place only the first bore over the tall round locator. Hold the second bore clear of the short pin.',
         '先将第一孔套在长圆销上，保持第二孔离开短销。'),
'seat':('Guide the bridge onto the tall then short pin. Transfer its weight to the three rests, release and withdraw.',
        '桥板先套长销再套短销，确认三处支承接住桥板后松开并撤离。'),
'inspect':('Fit the plate onto both pins tall first. Release it on three supports. Probe the two tall-pin lands in order, then the short-pin end and retract.',
           '桥板先套长销再套短销，稳定支承后撤爪。按顺序触测长销侧两处和短销侧一处，再撤回测头。')}
class Bridge(Coordinated):
    version='locator-1.0'
    def language(self,k,lang):
        txt=ORDERS[self.mode][int(lang.startswith('zh'))]
        if k=='feed':
            txt=('从料座开始。' if lang.startswith('zh')else 'Start at the feeder. ')+txt
        elif self.mode!='lift':
            txt=('从夹持状态开始。'if lang.startswith('zh')else 'Start with the plate held. ')+txt
        return txt
    def design(self,seed):
        from datumplate.presets import expanded
        return expanded(seed,self.layout,self.precision,self.variant)
    def assemble(self,c):
        from datumplate.meter import Rig,Monitor
        a=Rig(c)
        return a,Monitor(a)
    def state_space(self):
        return dict(bridge_pose=free(7),velocity=free(6),stock=free(3),fixture=free(7),pins=free(6),rests=free(9),
                    probe=free(3),stroke=free(2))
    def state_data(self):
        c=self.c;d=self.a.d;b=self.servos[0].base
        q=d.qpos[17:24].copy()
        # mj_step leaves the live forward transforms at the beginning of the last interval.
        import mujoco as mj
        out=self.clone.d;out.qpos[:]=d.qpos
        mj.mj_kinematics(self.a.m,out)
        ruby=self.a.m.geom('ruby')
        t=out.body('stylus')
        probe=t.xpos+t.xmat.reshape(3,3)@ruby.pos
        poles=np.c_[c.dowels,c.heights]
        seats=np.c_[np.asarray(c.stations),c.pad_error]
        def world(v):return c.world(v)*.001-b
        def positions(arr):return np.concatenate([world(c.center+x)for x in arr])
        return dict(bridge_pose=np.r_[q[:3]-b,np.roll(q[3:],-1)],velocity=d.qvel[17:].copy(),
                    stock=world(c.stock),fixture=aspose(world(c.target),c.Rm),pins=positions(poles),
                    rests=positions(seats),probe=probe-b,stroke=np.r_[d.qpos[16],d.qvel[16]])
    def tools(self):
        c=self.c
        return 'AC-One gauge and contact shoes',dict(offsets_mm=[list(c.left),list(c.right)],tilt_deg=[c.ltheta,c.rtheta],
             signs=[c.lsign,c.rsign],radius_mm=c.probe_radius,distributed=c.distributed,
             tool='DP15-01',film='bridge-plate-01'),'AC dual A252b DP15'
    def prepare(self,seed):
        from datumplate.station import before
        return before(self.a,seed,self.mode)
    def start_info(self):
        from datumplate.station import current
        return current(self.a)
    def verify_prefix(self,z):
        from datumplate.station import validate
        return validate(self.a,z,self.mode)
    def cutoff(self,z):
        from datumplate.meter import stop
        return stop(z)
    def view(self,*args):
        from datumplate.preview import Image
        return Image(*args)
    def dense(self,o):
        target=o['stock']+[0.,0.,.040] if self.mode=='lift' else o['fixture'][:3]
        return float(.005*np.exp(-np.linalg.norm(o['bridge_pose'][:3]-target)/.025))
    def grade(self,r):
        from datumplate.grade import judge
        return judge(self.a,r,self.witness.summary(),self.mode)
class Lift(Bridge):mode='lift';task='metrology.bridge.lift/v1'
class Lead(Bridge):mode='first';task='metrology.bridge.first/v1'
class Mount(Bridge):mode='seat';task='metrology.bridge.seat/v1'
class Inspect(Bridge):mode='inspect';task='metrology.bridge.inspect/v1'
TASK={cls.mode:cls.task for cls in (Lift,Lead,Mount,Inspect)}
def register_bridge(register):
    for cls in (Lift,Lead,Mount,Inspect):register(cls.task,cls)
