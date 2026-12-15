"""Versions with actual joint limits verified at every integration step, including handoff.
Existing versions stay addressable for exact reproduction of their original mechanics tests.
"""
from pathlib import Path
from metrology import acone as ac
from .rail import ProfiledRailStation
from .terminal import TerminalStation
from .spindle import Seating
from .m2 import ModuleStation
from .ffc import DualFFC

class Rated:
    def _instrument(self):
        w=self.witness
        if not hasattr(w,'rates'):
            ac.attach(w,Path('experiments')/self.fixture_dir/'monitor.so')
        if self.cursor==0:w.rates.fill(0.)
    def _apply(self,q,n):
        self._instrument()
        return super()._apply(q,n)
    def _advance(self,u,n):
        self._instrument()
        return super()._advance(u,n)
    def _finish(self):
        out=super()._finish()
        out['v']=self.version
        if self.cursor:
            s=ac.summary(self.witness.rates,self.a.m)
            assert s['ticks']==out['ticks']
            out['actuation']=s
            ok=all(s[k]for k in ('speed','effort','travel'))
            out['mechanical_pass']=out['strict']
            out['strict']=out['strict']and ok
            if out.get('detail'):
                g=out['detail']
                for k in ('speed','effort','travel'):g['checks']['ac_'+k]=s[k]
                g['failed']=[k for k,v in g['checks'].items()if not v]
                g['passed']=bool(g['passed']and ok)
        return out
class Board(Rated,ModuleStation):
    fixture_dir='edgekey';task='electronics.storage.m2_2280/v2';version='edge-2.0'
class Flex(Rated,DualFFC):
    fixture_dir='flexlock';task='electronics.ffc.flip_lock/v2';version='ffc-2.0'
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs);self.task=type(self).task
    def specification(self):
        r=super().specification();r['task']=self.task
        return r
class Relay(Rated,ProfiledRailStation):
    fixture_dir='railmount';task='cabinet.relay.ns35/v3';version='rail-3.0'
    def prepare(self,seed):
        from metrology.slides import rail
        return rail(self.a,seed)[0]
class Terminal(Rated,TerminalStation):
    fixture_dir='springwire';task='cabinet.terminal.wire/v2';version='pt-2.0'
    def prepare(self,seed):
        from metrology.slides import wire
        return wire(self.a,seed)[0]
class Removal(Terminal):
    task='cabinet.terminal.service/v2';service=True
class Fit(Rated,Seating):
    fixture_dir='spindlering';task='machine.spindle.seat/v2';version='sp-2.0'
    def prepare(self,seed):
        from spindlering.retime import initial_tape
        return initial_tape(self.a,self.mode,seed)
class Retain(Fit):
    task='machine.spindle.retain/v2';mode='install'
class Pull(Fit):
    task='machine.spindle.prove/v2';mode='complete'
TYPES=(Board,Flex,Relay,Terminal,Removal,Fit,Retain,Pull)
def register_actuation(register):
    for x in TYPES:register(x.task,x)
