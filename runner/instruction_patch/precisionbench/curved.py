"""Curvature-refined O-ring. Keep the v1 interface available for legacy tapes."""
from dataclasses import asdict
from .seal import Transfer as Base,Journal
TRANSFER='hydraulics.seal.transfer/v2'
INSTALL='hydraulics.seal.install/v2'
class Transfer(Base):
    task=TRANSFER;version='seal-2.0'
    def __init__(self,protocol,*,subarc=3,**options):
        if type(subarc)is not int or subarc not in (3,5):raise ValueError('three or five chords per section')
        self.subarc=subarc
        super().__init__(protocol,**options)
    def specification(self):
        s=super().specification();s['options']['subarc']=self.subarc
        return s
    def design(self,seed):
        from pistongland.curved import Curved
        return Curved(**asdict(super().design(seed)),subarc=self.subarc)
    def assemble(self,c):
        from pistongland.curved import ArcMachine
        a=ArcMachine(c)
        return a,Journal(a)
    def tools(self):
        name,s,tag=super().tools()
        return name,dict(s,contact_chords=self.c.subarc),tag
class Install(Transfer):
    task=INSTALL;mode='install'
def register_curved(register):
    register(TRANSFER,Transfer)
    register(INSTALL,Install)
