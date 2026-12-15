"""Optional physical changes to the smooth, upper M3 guide. Preserve the legacy and nominal task identity."""
from types import SimpleNamespace
from functools import partial
import mujoco as mj
from .fasten import M3,TASK
from .servo import Servo
class DifferentBore(M3):
    def __init__(self,protocol,*,mode,variant,**kw):
        from fastener.guide import ALLOW
        if variant not in ALLOW or variant=='nominal':raise ValueError('unknown M3 radial allowance')
        # All archived handoffs occurred on the original plate. Never transplant one into a changed fixture.
        if mode in ('undo','store')or (mode=='drive'and protocol.start=='handoff'):
            raise ValueError('the archived checkpoint uses the original bore')
        self.radial=variant
        super().__init__(protocol,mode=mode,variant='nominal',**kw)
        self.variant=self.radial
    def _compile(self,idx):
        from fastener.guide import compile_bore,ALLOW
        from fastener.sensing import Native
        from fastener.pocket import design
        assert idx==0 and not self.conditional
        m,d=compile_bore(self.radial);self.case_id=idx
        m.opt.timestep=design(0,self.layout,self.precision).step
        self.a=SimpleNamespace(m=m,d=d,a=0,tip='right_tcp',active=slice(0,8))
        self.servo=Servo(self.a,self.protocol);self.action_space=self.servo.action_space
        self.witness=Native(m);self.projection=mj.MjData(m)
    def _capture(self):
        from fastener.capture import View,objects
        from fastener.guide import ALLOW
        if self.eye is None:
            p=self.protocol;kit=objects(self.a.m);kit['clearance']=.001*ALLOW[self.radial]
            self.eye=View(self.a.m,p.width,p.samples,p.render_threads,dict(kit=kit))
        return super()._capture()
    def _finish(self):
        from fastener.guide import ALLOW
        return dict(super()._finish(),radial_um=ALLOW[self.radial])
def factory(protocol,*,mode,variant='nominal',**kw):
    cls=M3 if variant=='nominal'else DifferentBore
    return cls(protocol,mode=mode,variant=variant,**kw)
def register_bores(register):
    for mode,name in TASK.items():register(name,partial(factory,mode=mode))
