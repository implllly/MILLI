"""Frozen public benchmark starts. No private test claim. No learned controllers or privileged motion defaults.
Families share layouts only inside a split, including across arms. Each stress case points to one base test.
An out-of-tolerance part is not automatically solvable; stress rows are reported separately.
"""
from dataclasses import dataclass
from .catalog import BY_NAME,check
from .core import make,ProtocolSpec
from .longform import LongProtocol
VERSION='pb-15-20261215.1'
SEED=6452800
OFF='hydraulics.seal.offset/v1'
SPECIAL={'mechanical.m3.undo/v1','mechanical.m3.store/v1'}
BODIES=('ac','piper','l5','panda')
# index is a physical station, not a subtask. Stress never changes the factory for any other station.
STRESS={2:('inverted',)*4,4:('bore_030','bore_045','bore_100','bore_150'),
    5:('tight','roomy','tight','roomy'),6:('thin','thick','soft','stiff'),
    7:('snug_key','relaxed_key','thin','boundary'),8:('rail_348','rail_352','hard','soft'),
    9:('tight','wide','soft_leaf','hard_leaf'),10:('tight','easy','wide_channel','soft'),
    11:('dry','oiled','deep','narrow'),12:('soft','hard','thin','thick'),
    13:('weak','firm','loose','narrow'),14:('slim','thick','deep','hard'),15:('d-19','d+19','tight','limit')}
@dataclass(frozen=True)
class Case:
    key:str
    station:int
    task:str
    arm:str
    start:str
    seed:int
    split:str
    layout:str
    variant:str
    paired:str=''
    def options(self):
        opt=dict(arm=self.arm,layout=self.layout,precision='full')
        if self.station!=1:opt['variant']=self.variant
        return opt
    def open(self,observation='rgb_proprio',command='joint',*,hz=20,horizon=200,
             width=320,samples=4,stride=1,maximum_chunk=12,language='zh',render_threads=1,
             hand='auto',legacy=False):
        cls=LongProtocol if horizon>15*hz and self.station==4 else ProtocolSpec
        cameras=BY_NAME[self.task].cameras(self.arm)if observation in ('rgb','rgb_proprio')else ()
        p=cls(observation=observation,command=command,cameras=cameras,start=self.start,language=language,
             hz=hz,horizon=horizon,width=width,samples=samples,stride=stride,maximum_chunk=maximum_chunk,
             render_threads=render_threads)
        from robot_views import check_hand, check_route
        check_hand(hand, self.arm)
        opts=self.options()
        if self.arm=='ac' and self.station in (1,2,3) and not legacy:
            from workpose.registered import encode
            opts['layout']=encode(self.seed,hand)
        env=make(self.task,p,**opts)
        try:
            check_route(env,hand)
            if legacy:
                from milli_layouts.cameras import configure
                configure(self,env,'active')
            return env
        except Exception:
            env.close()
            raise
def cases():
    check()
    for number,(task,site)in enumerate(BY_NAME.items(),1):
        i=site.index;start=site.role(task)
        for arm in BODIES if i==1 else ('ac',):
            base=f'{number:02}-{arm}-'
            if task in SPECIAL:
                for n,s in enumerate(('dev','val','test','test')):
                    yield Case(base+'c'+str(n),i,task,arm,start,n,s,'fixture','nominal')
                continue
            for j in range(16 if i in STRESS else 20):
                split='dev' if j<4 else 'val' if j<8 else 'test'
                layout='r070' if task==OFF else 'jitter'
                seed=SEED+100*i+j
                key=base+f'n{j:02}'
                yield Case(key,i,task,arm,start,seed,split,layout,'nominal')
                if i in STRESS and 8<=j<12:
                    if task==OFF:
                        custom=('r120','r200','r120','r200')[j-8];variant='nominal'
                    else:
                        custom=layout;variant=STRESS[i][j-8]
                    yield Case(base+f's{j:02}',i,task,arm,start,seed,'stress',custom,variant,key)
def schedule():
    rows=list(cases())
    by={c.key:c for c in rows}
    assert len(by)==len(rows)==688
    assert len({(c.task,c.arm)for c in rows})==36
    assert len({(c.task,c.arm,c.layout,c.variant,c.seed)for c in rows})==len(rows)
    ownership={}
    for c in rows:
        if c.paired:
            p=by[c.paired]
            assert p.split=='test'and (c.arm,c.task,c.seed)==(p.arm,p.task,p.seed)
            assert (c.layout,c.variant)!=(p.layout,p.variant)
        block='test'if c.paired else c.split
        assert ownership.setdefault((c.station,c.seed),block)==block
    return by
if __name__=='__main__':
    from collections import Counter
    print(VERSION,Counter(c.split for c in schedule().values()))
