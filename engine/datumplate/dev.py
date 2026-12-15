"""Prespecified reference motions, grip controls, probe omissions and deliberately invalid loads."""
from .record import *
def add(rows,label,name,task,part=None,motion=None,match=None,**extra):
    t=Nest()if part is None else part
    if motion is None:motion=Recipe(mode=task)
    if match:
        base=spec(match[0])['runs'][int(match[1:])-1]
        assert base['key']==match
        motion=Recipe(**base['recipe'])
    rows.append(dict(key=f'{label}{len(rows)+1:02d}',name=name,task=task,design=asdict(t),
        recipe=asdict(motion),matched=match,**extra))
def boards():
    rows=[];c=Nest();p=Recipe()
    def go(name,task='inspect',d=None,**kw):
        a=kw.pop('mode',task)
        add(rows,'C',name,task,d,replace(p,mode=a,**kw))
    for k in ('inspect','seat','lift','first'):go('reference',k)
    go('not_released','seat',mode='held')
    go('only_primary','seat',mode='first')
    go('skipped_probe','inspect',mode='seat')
    go('repeat_middle',measured=(0,1,1))
    go('two_only',measured=(0,2))
    go('reverse_order',measured=(2,1,0))
    go('touch_light',stroke=.31)
    go('overload_gauge',stroke=2.61)
    go('second_first',measured=(1,0,2))
    go('no_gauge',measured=())
    go('dropping','seat',land=1.65)
    go('lateral_error','seat',align=(.42,.0,.0,.0))
    go('angular_error','seat',align=(.0,.0,.0,.456))
    go('guide_error','seat',start=(-2.08,.0,.0,.0))
    go('no_grip','seat',bite=-.23)
    go('slight_grip','seat',bite=.27)
    go('lower_slow','seat',speed=.48)
    go('lift_wrong','seat',pick=(.0,.0,3.,.0))
    go('short_contact',peck=.018)
    go('stop_above','seat',mode='hover')
    schedule('C',rows,__file__)
if __name__=='__main__':boards()
