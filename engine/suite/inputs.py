"""Exercise distribution paths. No reference controls, training or calibration edits."""
from precisionbench.arena import schedule,OFF,SPECIAL
from precisionbench.catalog import BY_NAME,hold
from .regression import rights,fingerprint
import sys
def get(keys,vision):
    for c in keys:
        with_images=vision and BY_NAME[c.task].primary==c.task
        e=c.open('rgb_proprio'if with_images else'proprio',horizon=1,hz=50,width=128,samples=2)
        try:
            obs,info=e.reset(seed=c.seed)
            rights(obs,e.protocol);assert not info
            u=hold(obs)
            o,r,done,over,x=e.step(u);rights(o,e.protocol)
            assert (r,done,over,x)==(0.,False,True,{})and not e.report()['strict']
            print(c.key,e.task if hasattr(e,'task')else c.task,len(obs.get('images',{})),fingerprint((obs,o,e.report())),flush=True)
        finally:e.close()
def probe(vision):
    # Four distinct M3 archives plus a physical stress case. Include default arms.
    cases=[c for c in schedule().values()if c.task in SPECIAL or c.key.endswith('n00')or c.key=='04-ac-s08']
    get(cases,vision)
    print('complete',len(cases),flush=True)
if __name__=='__main__':probe('--onboard'in sys.argv)
