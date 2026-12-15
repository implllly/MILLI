"""Version-locked development suite. Camera profiles identify active hands, not frame selection by the policy."""
from dataclasses import dataclass
from .core import TASKS,ProtocolSpec,make
from .longform import LongProtocol
from .ethernet import CAM
from .bimanual import CAMERAS
import numpy as np
@dataclass(frozen=True)
class Site:
    index:int
    code:str
    title:str
    side:str
    names:tuple
    @property
    def primary(self):return self.names[0]
    def cameras(self,arm='ac'):
        if self.index==1:
            if arm not in CAM:raise ValueError('unknown embodiment')
            return CAM[arm]
        if arm!='ac':raise ValueError('embodiment not integrated here')
        return {'L':('head','left_wrist'),'R':('head','right_wrist'),'LR':CAMERAS}[self.side]
    def role(self,name=None):
        if name is not None and name not in self.names:raise ValueError('wrong task')
        task=name or self.primary
        if task in ('mechanical.m3.undo/v1','mechanical.m3.store/v1'):return 'handoff'
        return 'feed'
    def options(self,name=None,arm='ac'):
        self.cameras(arm);self.role(name)
        opts={'arm':arm}
        if (name or self.primary)=='hydraulics.seal.offset/v1':opts['layout']='aligned'
        return opts
    def open(self,profile='rgb_proprio',action='joint',steps=100,rate=20,*,name=None,arm='ac',start=None,**kwargs):
        task=name or self.primary
        sensors=self.cameras(arm) if profile in ('rgb','rgb_proprio')else ()
        if steps>rate*15 and self.index!=4:raise ValueError('duration outside this station')
        cls=LongProtocol if steps>rate*15 else ProtocolSpec
        p=cls(observation=profile,cameras=sensors,command=action,horizon=steps,hz=rate,
              start=start or self.role(task),**kwargs)
        return make(task,p,**self.options(task,arm))
def s(n,code,title,side,ids):
    return Site(n,code,title,side,tuple(ids.split()))
SITES=(
 s(1,'RJ45','工业交换机网线','R','industrial.rj45.port5/v1'),
 s(2,'USBC','USB-C 板端连接','L','electronics.power.type_c/v2'),
 s(3,'USBA','USB-A 数据采集仪','R','instrument.daq.type_a/v1'),
 s(4,'M3','M3 螺钉与扳手','R','mechanical.m3.half/v1 mechanical.m3.drive/v1 mechanical.m3.undo/v1 mechanical.m3.store/v1 mechanical.m3.cycle/v1'),
 s(5,'ICSP','开发板排针','L','electronics.uno.icsp/v1'),
 s(6,'FFC','翻盖排线','LR','electronics.ffc.flip_lock/v2'),
 s(7,'SSD','存储模组','LR','electronics.storage.m2_2280/v2'),
 s(8,'DIN','导轨继电器','LR','cabinet.relay.ns35/v3'),
 s(9,'PT','弹簧端子接线','LR','cabinet.terminal.wire/v2 cabinet.terminal.service/v2'),
 s(10,'SP','轴承与挡圈','LR','machine.spindle.prove/v2 machine.spindle.seat/v2 machine.spindle.retain/v2'),
 s(11,'OR','O 形密封圈','LR','hydraulics.seal.install/v2 hydraulics.seal.transfer/v2 hydraulics.seal.offset/v1'),
 s(12,'OP','光学镜片与压圈','LR','optics.lens.retain/v1 optics.lens.seat/v1'),
 s(13,'WP','线束走线与扣装','LR','panel.branch.pull/v1 panel.branch.retain/v1 panel.branch.ordered/v1'),
 s(14,'MS','标定玻片','LR','metrology.slide.cycle/v2 metrology.slide.extract/v2 metrology.slide.seat/v2 metrology.slide.guided/v2'),
 s(15,'DP','双销检具','LR','metrology.bridge.inspect/v1 metrology.bridge.lift/v1 metrology.bridge.first/v1 metrology.bridge.seat/v1'))
BY_NAME={t:s for s in SITES for t in s.names}
def latest(t):
    stem=t.split('/v')[0]
    return max((q for q in TASKS if q.split('/v')[0]==stem),key=lambda x:int(x.rsplit('/v',1)[1]))
def check():
    assert tuple(s.index for s in SITES)==tuple(range(1,16))
    assert len({s.code for s in SITES})==len(SITES)
    assert sum(len(s.names)for s in SITES)==len(BY_NAME)==33
    assert {latest(q)for q in TASKS}==set(BY_NAME)
def hold(o,kind='joint'):
    q=o['target_q'];g=o['target_gripper']
    k=len(g)
    if kind=='joint':p=q.reshape(k,-1)
    elif kind=='pose_base':p=o['tcp'].reshape(k,7)
    elif kind in ('delta_base','delta_tool'):p=np.zeros((k,6))
    else:raise ValueError('unknown public action')
    return np.c_[p,g].ravel()
if __name__=='__main__':
    check()
    for v in SITES:print(v.index,v.code,v.primary,len(v.names),v.cameras())
