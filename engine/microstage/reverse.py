"""Recover a seated glass via secondary edge contact, regrip and keyed entry from the open side of its source bay."""
from .layout import *
def retrieve(c,p,g,pre,m,arc):
    # On the closed stage a full-width cradle cannot simply descend around an aligned slide.
    # Shift the long edge away from the fence in the open segment between two hardened stops.
    touch=p.regap*.5-c.inset-c.depth-c.width*.5
    near=c.center+[p.nudge_x,touch-.39,p.nudge_z]
    bias=near+[0.,.39+p.nudge,0.]
    at=c.socket+[p.reg_x,p.reg_y,.005]
    yield from m('return',.419,near+[0.,0.,23.],pre,gap=p.regap)
    yield from arc('engage',.259,.0,.002,4.1,.0)
    yield from arc('reopen',.377,.002,p.lever)
    if p.nudge>0.:
        yield from m('line_up',.307,near)
        yield from m('index',.264,bias)
        yield from m('pause',.059)
        yield from m('back',.182,near)
        yield from m('raise',.224,near+[0.,0.,11.])
    yield from m('reposition',.328,at+[0.,0.,11.],gap=p.release_gap)
    yield from m('regain',.206,at)
    yield from m('again',.208,gap=c.width+2.*c.inset+.067)
    yield from m('pinch',.201,gap=c.width+2.*c.inset-p.bite)
    yield from m('test',.071)
    dst=at.copy();dst[2]=p.height
    yield from m('remove',.426,dst)
    ins=g+[p.pull,p.correction,p.dock-p.pick_z]
    front=ins.copy();front[2]=p.height
    yield from m('carry_back',p.travel,front)
    yield from arc('uncock',.484,p.lever,.011)
    yield from arc('return_tab',.231,.011,.0,.0,4.1)
    yield from m('align_tray',.375,ins+[0.,0.,2.8])
    yield from m('lower_tray',.216,ins)
    yield from m('return_slot',.332,ins-[p.pull,0.,p.dock-p.reload])
    yield from m('unlock',.212,gap=30.1)
    yield from m('clear',.445,g+[0.,0.,24.],pre+[-10.,8.,31.])
    yield from m('parked',p.tail)
